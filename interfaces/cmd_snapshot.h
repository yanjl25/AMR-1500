/**
 * @file    cmd_snapshot.h
 * @brief   命令快照 —— ROS 下行命令进入控制环的**唯一通道**。
 *
 * 架构约束（DEVELOPMENT_GUIDE.md 5.4 / ADR-0001 C1～C2）：
 *   - 唯一写入者：L6 app_bridge（MicroRosTask）；
 *   - 读者：L3 cmd_arbiter，在自己的周期内**主动读取**；
 *   - L6 写完即返回，**不等待、不参与任何控制运算**；
 *   - 快照必须携带 seq / stamp / valid_until，读者自行判断过期。
 *
 * 因此本模块不提供「回调」「通知」「阻塞等待」任何形式的反向唤醒。
 */
#ifndef AMR_CMD_SNAPSHOT_H
#define AMR_CMD_SNAPSHOT_H

#include "amr_types.h"

/**
 * @brief 命令有效期上限，单位 us（= 1 秒）。
 *
 * 命令有效期越长，「失联后仍按旧指令运动」的风险窗口越大。架构上要求
 * 200 ms 级应急停车（见 ADR-0001 C6），因此这里把任何单条命令的 TTL
 * 硬性压在 1 秒以内，超出的写入一律拒绝。
 */
#define AMR_CMD_TTL_MAX_US  (1000000u)
/* Native explicit all-zero velocity: bounded local ramp completion, not a
 * renewed receive lease. 2m/s / 0.5m/s2 = 4s, plus 0.5s scheduling margin.
 * Does not extend the nonzero command receive timeout. */
#define AMR_CMD_ZERO_STOP_MAX_US (4500000u)

/* ------------------------------------------------------------------ */
/* 命令内容                                                            */
/* ------------------------------------------------------------------ */

/** 控制模式。ESTOP 由安全层置位，应用层不得写入。 */
typedef enum {
    CMD_MODE_STOP     = 0, /**< 零速停机            */
    CMD_MODE_VELOCITY = 1, /**< 底盘速度控制        */
    CMD_MODE_ESTOP    = 2  /**< 安全层强制停机      */
} cmd_mode_t;

/** 底盘速度命令。 */
typedef struct {
    amr_mm_s_t   linear;   /**< 线速度，+ 前进 / - 后退 */
    amr_mrad_s_t angular;  /**< 角速度，+ 逆时针        */
    cmd_mode_t   mode;
    bool         enable;   /**< 运动使能请求            */
} cmd_chassis_t;

/* ------------------------------------------------------------------ */
/* 快照                                                                */
/* ------------------------------------------------------------------ */

typedef struct {
    amr_validity_t validity;
    cmd_chassis_t  chassis;
    uint32_t       rx_seq;   /**< 本条命令的接收序号，回填给上行状态 */
    uint32_t       session;  /**< 内部连接代次 */
    uint32_t       ttl_us;   /**< 内部接收寿命，0沿用无限；避免回绕到0哨兵延长寿命 */
    bool           discard_on_expiry; /**< 本地接收租期：控制读首次发现过期即清缓存 */
} cmd_snapshot_t;

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */

/** @brief 清空快照（上电调用），seq 归零表示「无有效命令」。 */
void cmd_snapshot_init(void);

/** Invalidate the last command on host disconnect; preserve an ESTOP latch. */
void cmd_snapshot_invalidate(void);
/** Local startup-supervisor recovery transaction only, after fresh stop/hold
 * and source-owner authorization. Clears a command ESTOP, never replays a goal. */
void cmd_snapshot_confirm_local_reset(void);

/**
 * @brief 发布一条底盘命令（唯一写入者：L6）。
 *
 * @param c    命令内容，不得为 NULL
 * @param seq  命令序号（来自 ROS 消息），必须非 0
 * @param now  当前时刻
 * @param ttl  有效期时长；到期后读者应视为无命令。0 表示永不过期
 * @return AMR_OK / AMR_ERR_PARAM
 */
amr_rc_t cmd_snapshot_write_chassis(const cmd_chassis_t *c, uint32_t seq,
                                    amr_time_us_t now, amr_time_us_t ttl);
/** Native Topic receive path: local seq/TTL, and atomically discard an expired
 * snapshot on the first control read. Does not clear a concurrently newer
 * snapshot or an ESTOP latch. An enabled all-zero velocity command owns local
 * ramp completion for at most AMR_CMD_ZERO_STOP_MAX_US from the first zero;
 * repeated zeros do not extend it. Invalidation/ESTOP/nonzero cancel it.
 * Legacy source-clock tracking keeps its old API. */
amr_rc_t cmd_snapshot_write_received_chassis(const cmd_chassis_t *c,uint32_t local_seq,
    amr_time_us_t now,amr_time_us_t ttl);

/** @brief 由 L3 调用，安全层强制置停机（不改变 seq）。 */
void cmd_snapshot_force_estop(void);

/** @brief 读取一份一致的快照副本（读者：L3 与诊断）。 */
void cmd_snapshot_read(cmd_snapshot_t *out);

/**
 * @brief 读取并判定**是否存在可执行的运动命令**。
 *
 * 以下任一情况返回 false（此时 out 内容未定义）：
 *   - 从未写入过（seq == 0）；
 *   - 命令已过期（本地零速减速完成窗口内可超过接收 TTL）；
 *   - **ESTOP 已锁存** —— 这是锁存状态而不是命令，绝不能被控制环当成
 *     运动指令执行。
 *
 * 需要读取锁存状态本身时，改用 cmd_snapshot_read() 取原始快照，
 * 再从 chassis.mode 判断。
 */
bool cmd_snapshot_read_valid(cmd_snapshot_t *out, amr_time_us_t now);

/**
 * @brief 取最后接收序号（用于上行回填「最后接收序号」）。
 */
uint32_t cmd_snapshot_last_rx_seq(void);

typedef struct {
    uint32_t last_rx_seq;
    uint32_t last_exec_seq;
    bool valid;
} cmd_tracking_t;

/** 两侧目标提交成功后调用；不表示驱动器确认或动作完成。 */
void cmd_snapshot_mark_executed(const cmd_snapshot_t *cmd, amr_time_us_t now);
/** 原子读取当前连接会话的接收和执行序号。 */
void cmd_snapshot_read_tracking(cmd_tracking_t *out);

#endif /* AMR_CMD_SNAPSHOT_H */
