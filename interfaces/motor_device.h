/**
 * @file    motor_device.h
 * @brief   L2 电机设备层契约 —— 每台驱动器的上线、使能、目标值与健康状态。
 *
 * ===========================================================================
 * 本层只认"驱动器值"，**不认识"前进 / 后退"**
 * ===========================================================================
 *
 *   下发：`amr_motor_set_target()` 的 value 是**驱动器单位、驱动器符号**，
 *         本层原样交给 RPDO3，不做任何取反。
 *   回读：`position_inc` / `velocity` 也**不做取反**（§6.2：镜像只影响下发）。
 *
 *   ⇒ **镜像符号表在整个系统里只存在一处：`chassis_control`。**
 *     这是刻意的：§6.3.6 记下的那次教训（判据方向反了）说明符号一旦有两处出处，
 *     现场表现就是"发前进、车原地打转"，而两处都"看起来对"。
 *
 *   ⇒ 调用链固定为：`twist_to_drive()`（出驱动器值）→ `set_target()`（原样发）。
 *     **不要**在这两者之间再插一层符号处理。
 *
 * ===========================================================================
 * 初始化是**非阻塞状态机**，不是一段顺序代码
 * ===========================================================================
 *
 *   实测（§6.3.5）要求使能序列**逐级**且**级间留时间**：
 *   同为"两笔写都回了接受"，级间 10 ms 时 node2 就停在 Ready 不动。
 *   而本层跑在任务里，不能阻塞 —— 于是把序列做成表（见 motor_device.c），
 *   由 `amr_motor_update()` 逐步推进。
 *
 *   顺序（每级实测根因都写在 motor_device.c 的序列表里）：
 *     错误复位 → 速度模式(回读确认) → 加速度(回读确认) → 0x06 → 0x07 → 0x0F
 *   最后等 `OP_EN`，**超时即上报故障**，不静默带着不可用的驱动器继续跑。
 */
#ifndef AMR_MOTOR_DEVICE_H
#define AMR_MOTOR_DEVICE_H

#include "amr_types.h"
#include "device_if.h"

/* ------------------------------------------------------------------ */
/* 角色 ↔ 节点                                                         */
/* ------------------------------------------------------------------ */

/**
 * ⚠️ **左右是实测定的，不是按节点号猜的**（§6.3）：
 *    `node1` = 左轮（前进 = 指令**负**）、`node2` = 右轮（前进 = 指令**正**）。
 */
typedef enum {
    AMR_MOTOR_WALK_LEFT = 0,   /**< `node1` */
    AMR_MOTOR_WALK_RIGHT,      /**< `node2` */
    AMR_MOTOR_LIFT,            /**< `node3`（举升；**本版不启用**） */
    AMR_MOTOR_ROTATE,          /**< `node4`（托盘旋转；**本版不启用**） */
    AMR_MOTOR_ROLE_COUNT
} amr_motor_role_t;

/** 角色 → CAN 节点号（1..4）。角色非法时返回 0。 */
uint8_t amr_motor_node_of(amr_motor_role_t role);

/** 节点号 → 角色。不属于本车时返回 false。 */
bool amr_motor_role_of_node(uint8_t node, amr_motor_role_t *out_role);

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

typedef enum {
    AMR_MOTOR_ST_UNINIT = 0,  /**< 未启动（也不参与故障聚合）           */
    AMR_MOTOR_ST_PROBING,     /**< 初始化序列进行中                     */
    AMR_MOTOR_ST_READY,       /**< 已 `OP_EN`，可接收目标值             */
    AMR_MOTOR_ST_FAULT,       /**< 序列失败 / 运行中检出故障；需 `restart` */
    AMR_MOTOR_ST_WALK_RELEASED /**< 左右轮急停松轴流程；不是运动READY，详见验证标志 */
} amr_motor_state_t;

/**
 * 多久收不到**任何响应**就判离线。
 *
 * ⚠️ **判据是"最近一次任何响应"，不是"心跳"**（2026-10-08 台架实测）：
 *    这四台驱动器**根本不发心跳** —— 台架探针的 `hb_last` 从头到尾没出现过，
 *    而 SDO 读写一切正常。
 *    §5 说"node1/2 静止时沉默、应看心跳"，但实际连心跳都没有 ⇒ 只认心跳会把
 *    **活着的驱动器判成离线**，而"离线"又触发兜底发 0 ⇒ 一边被命令驱动、
 *    一边被归零，车永远不动。
 *    ⇒ 取"最近一次**任何**响应"：SDO 响应 / TPDO2 / 心跳。
 *      其中状态字轮询每 500 ms 一次，本身就是最可靠的活性证据。
 */
#define AMR_MOTOR_ALIVE_TIMEOUT_US  3000000u

/**
 * 判定离线后重发"兜底 0"的最小间隔。
 *
 * ⚠️ 必须有：本层跑在 1 ms 任务里，不限流就是 1000 帧/s × 2 台。
 */
#define AMR_MOTOR_ZERO_REPEAT_US     100000u

/** `READY` 状态下轮询状态字的周期（故障位只在 SDO 通道，见 §4.1）。 */
#define AMR_MOTOR_SW_POLL_US      500000u

/** Wheel position fallback: 100Hz read budget gives the 50Hz Odometry
 * publisher a new pair even with asynchronous SDO/CAN task phases. */
#define AMR_MOTOR_POSITION_POLL_US 10000u

typedef struct {
    amr_motor_state_t state;
    bool     online;          /**< 心跳窗口内。**与"有没有收到反馈"无关**（§5） */
    uint16_t status_word;     /**< `0x6041`（最近一次 SDO 读回；0 表示还没读到过） */
    bool sw_seen;             /**< 已成功回读过6041；时间0也可有效 */
    bool walk_release_inhibited; /**< 急停松轴流程锁定；禁止非零目标及自动重使能 */
    bool walk_release_verified;  /**< 6040=0006后，6041已确认Ready-to-switch-on */
    amr_time_us_t last_sw;     /**< 最近6041采样时间，与任意响应独立 */
    bool velocity_sdo_seen;
    int32_t velocity_sdo;      /**< 606C只读补采，绝不替代TPDO位置/停止验证缓存 */
    amr_time_us_t last_velocity_sdo; /**< 请求发起时间，迟到响应不续期 */
    uint32_t velocity_sdo_reads, velocity_sdo_errors;
    bool position_sdo_seen;
    int32_t position_sdo;
    amr_time_us_t last_position_sdo;
    uint32_t position_sdo_reads,position_sdo_errors;
    uint32_t tpdo2_config[4];   /**< 1801子索引1/2/3/5原始返回；type取低8位，时间取低16位 */
    uint8_t tpdo2_config_valid;
    /**
     * `0x60FF` 目标速度的**回读值** —— 驱动器**自己认的**设定值。
     *
     * 为什么需要它（2026-10-09，两次失控之后）：**旋转与顶升没有急停硬回路**
     * （现场确认：驱动器主电源无独立接触器）⇒ **软件是它们唯一的停止手段** ⇒
     * 而"发了 0 就算停"已经被证伪两次 ✗ ⇒ 必须回读。
     *
     * 判读（两种处置完全不同）：
     *   · 命令 0 后 `target_cmd != 0` ⇒ **0 没进那个对象**（通道 / COB-ID 问题）
     *   · `target_cmd == 0` 而 `velocity != 0` ⇒ **驱动器不认自己的设定值**（模式 / 配置）
     *
     * ⚠️ 与 `status_word` **量纲完全不同**，绝不能互相替代 —— 16,147 = `0x3F13`，
     *    bit3 恰好为 1，当成状态字就是一条假故障（见 `status_poll_finish`）。
     */
    int32_t  target_cmd;
    bool target_cmd_seen;     /* A default zero is not drive readback evidence. */
    amr_time_us_t last_target_cmd; /* Request time, never late arrival time. */
    int8_t   mode_actual;     /**< `0x6061` 实际模式（`0x6060` 只是请求值） */
    /**
     * `0x6063` 实际位置，inc（**驱动轴**，65536 = 1 转）。
     *
     * ⚠️ 2026-10-09 更正：这里原先写"**电机轴**"✗。行走轮那边实测出
     *    「驱动轴 → 轮 = 227/100」⇒ 电机→输出轴那段内部减速**已经包含在计数里**。
     *    这条陈旧注释害我们把里程换算错算成 4.4 倍，写清楚免得再犯。
     */
    int32_t  position_inc;
    int32_t  velocity;        /**< `0x606C` 实际速度，与指令同标度 */
    amr_time_us_t last_alive; /**< 最近一次**任何响应**的时刻（SDO 响应 / TPDO2 / 心跳） */
    amr_time_us_t last_fb;    /**< 最近 TPDO2 反馈时刻 */
    bool     fb_seen;         /**< 是否**收到过** TPDO2 —— 里程计的基准依据 */
    bool     hb_seen;         /**< 是否**收到过**心跳（诊断用：实测这四台不发） */
    uint16_t verify_fail;     /**< 初始化里"回读不符"的次数（诊断；致命项会直接转 FAULT） */
    uint16_t sdo_fail;        /**< 初始化里 SDO 失败次数（诊断） */
    /**
     * 丢失 `OP_EN`（驱动器自己撤使能）的次数 —— 2026-10-09 现场新增。
     *
     * 实测：LIFT 运行途中 `sw` 由 `0x5637` 掉到 `0x4231`（bit1/bit2 丢失、
     * **bit3 故障位为 0**）⇒ 本层此前毫无察觉，`st` 仍 READY、`f=0`
     * ⇒ 命令照发、机构不动、永不恢复 ✗ ✗ 它一涨就说明发生过这种事。
     */
    uint32_t op_lost_n;
    uint16_t err_code;        /**< 随之抓下的 `0x603F` 错误码（0 = 无错）      */
    uint32_t digital_in;      /**< 随之抓下的 `0x60FD` 数字输入（限位是否变位） */
    uint16_t din_func[5];     /**< 随之抓下的 DIN1~5 功能编码（0x2010.03~07）   */
    uint16_t ctrl_word;       /**< 随之抓下的 0x6040 控制字（0x0006=有 Shutdown 写）*/
    uint32_t stop_shutdown_n; /**< stop_verify 累计写 0x0006 撤使能的次数        */
    bool stop_pending;       /**< 普通零速停车仍在等待新反馈证明；不等于故障 */
    fault_bitmap_t faults;    /**< 本节点故障位 */
} amr_motor_status_t;

/* ------------------------------------------------------------------ */
/* 生命周期                                                            */
/* ------------------------------------------------------------------ */

/**
 * @brief 绑定 CANopen 层（注册上行回调）。**必须在 `amr_canopen_init()` 之后调用。**
 *
 * ⚠️ CANopen 层的 listener 是**单槽**的：本层是当前唯一消费者。
 *    将来若还有别的模块要收帧，得先把那里改成回调链 —— 不要在这里各set一次。
 *
 * @return `AMR_OK`；重复调用安全（会复位本层状态）
 */
amr_rc_t amr_motor_init(void);

/** 显式开启node1/2只读补采及发送参数核对；init后默认关闭。 */
void amr_motor_enable_velocity_poll(bool enable);
/** Read-only 6063 fallback for walk odometry, shares the unique SDO scheduler. */
void amr_motor_enable_position_poll(bool enable);
/* Boot-time opt-in: lift 60FF read-only at 50ms, same unique SDO owner. */
void amr_motor_enable_lift_target_poll(bool enable);
void amr_motor_enable_rotate_target_poll(bool enable);

/* One-shot, read-only commissioning audit for node3, default OFF at init.
 * Shares the motor-owned SDO slot. Raw values are evidence, never motion/brake
 * permission. Enable before tasks start; snapshot under caller critical section. */
#define AMR_LIFT_AUDIT_FIELDS 20u
typedef struct {
    uint16_t index;
    uint8_t subindex,expected_size,actual_size;
    bool completed,valid;
    amr_rc_t rc;
    uint32_t raw_value,abort;
    amr_time_us_t requested_at,received_at;
} amr_lift_audit_sample_t;
typedef struct {
    uint32_t generation;
    bool enabled,complete;
    uint8_t next;
    amr_lift_audit_sample_t samples[AMR_LIFT_AUDIT_FIELDS];
} amr_lift_audit_t;
void amr_motor_enable_lift_audit(bool enable);
void amr_motor_read_lift_audit(amr_lift_audit_t *out);

/* Independent node4 upload-only scan; no parameter writes or movement grant.
 * Enable only before tasks. The node id is retained in the evidence itself. */
#define AMR_ROTATE_AUDIT_FIELDS 24u
typedef struct {
    uint32_t generation;
    bool enabled,complete;
    uint8_t next,node_id;
    amr_lift_audit_sample_t samples[AMR_ROTATE_AUDIT_FIELDS];
} amr_rotate_audit_t;
void amr_motor_enable_rotate_audit(bool enable);
void amr_motor_read_rotate_audit(amr_rotate_audit_t *out);

/**
 * @brief 启动指定角色的初始化序列。**非阻塞**，立即返回。
 *
 * @param role_mask 位图，bit N = `1u << AMR_MOTOR_ROLE_*`。
 *                  本版只接受两台行走 —— node3/4 的通道未实测（§6 第 5 项），
 *                  传入它们会**明确返回 `AMR_ERR_PARAM`**（"先跑起来看看"在这里不合适）。
 * @param now       调用时刻。序列的等待与超时都以它为基准，由调用方传入。
 * @return `AMR_OK` / `AMR_ERR_PARAM`（含未启用的角色或空掩码）
 */
amr_rc_t amr_motor_start(uint32_t role_mask, amr_time_us_t now);

/**
 * @brief 周期推进：SDO 时序、使能序列、心跳窗口、状态字轮询。
 *
 * **不得阻塞**，内部无等待循环。建议与控制任务同节拍（1~5 ms）调用。
 */
void amr_motor_update(amr_time_us_t now);

/** CAN任务调用：急停停车后仅左右轮松轴；只有IN03恢复epoch变化才重使能。
 * active应包含物理急停及其锁存。松轴不等于机械抱闸已释放。 */
void amr_motor_walk_estop(bool active, uint32_t recovery_epoch, amr_time_us_t now);

/**
 * @brief 复位并重新初始化一个角色（故障恢复用）。非阻塞。
 *
 * 序列以 `0x6040 = 0x0086`（错误复位）开头，所以**无需上层先单独清错**。
 */
amr_rc_t amr_motor_restart(amr_motor_role_t role, amr_time_us_t now);

/* ------------------------------------------------------------------ */
/* 运行                                                                */
/* ------------------------------------------------------------------ */

/**
 * @brief 下发目标速度（**驱动器单位、驱动器符号**，见文件头）。
 *
 * 只在对应角色处于 `READY` 时受理 —— 给没使能的驱动器发目标值，
 * 驱动器不会执行，但会让上层误以为"指令已下达"，掩盖真正的失败。
 *
 * ⚠️ 这是**幂等覆盖**：不发送 ≠ 停止，驱动器会保持上一次的值。
 *    要停**必须显式发 0**（`amr_motor_all_stop()` 就是干这个的）。
 *
 * @return `AMR_OK` / `AMR_ERR_NOT_READY`（角色没在 READY）/
 *         `AMR_ERR_PARAM` / `AMR_ERR_BUSY`（CAN 邮箱满，调用方下个周期重发）
 */
amr_rc_t amr_motor_set_target(amr_motor_role_t role, int32_t value);
amr_rc_t amr_motor_set_walk_targets(const int32_t values[2]);

/**
 * @brief 请求一次**验证过的停止**（按角色掩码）。非阻塞。
 *
 * 为什么不能只"发一次 0"（2026-10-09 两次失控的教训）：
 *   **旋转与顶升没有急停硬回路**（现场确认：驱动器主电源无独立接触器）⇒
 *   软件是它们**唯一**的停止手段 ⇒ 而"发出去就当停住"已被证伪两次 ✗。
 *
 * 登记请求后，由 `amr_motor_update()` 按四级推进（每级都有可见的结果）：
 *
 *   ① 发 0（RPDO3）
 *   ② 等 ~50 ms，看 `target_cmd`（`0x60FF` 回读）为 0 且 `velocity` 为 0 ⇒ 确认 ✓
 *       未确认 ⇒ 重发，最多 `AMR_MOTOR_STOP_TRIES` 次
 *   ③ 仍未确认 ⇒ **撤销使能**：写 `0x6040 = 0x0006`（Shutdown）
 *   ④ 仍未确认 ⇒ 置 `FAULT_BIT_MOTOR_STOP_UNCONFIRMED` 并放弃
 *
 * ⚠️ **第 ④ 级才是这一版真正补上的东西**：没有它，上层无法区分
 *    "停住了" 与 "我发过命令了" —— 而那正是两次失控的共同点。
 *
 * @param role_mask 要停的角色掩码，**必须非空**（传 0 会被忽略并计数）
 * @param now       调用时刻
 */
void amr_motor_stop_verified(uint32_t role_mask, amr_time_us_t now);

/**
 * @brief **立刻**给所有已启动的角色发目标值 0。安全兜底用。
 *
 * 不读状态、不等待、不发 SDO —— 只把 0 塞进 RPDO3。
 * 返回**成功发出**的台数（0 表示一台都没发出去，调用方应升级处理）。
 */
unsigned amr_motor_all_stop(void);

/** @brief 读一份状态快照（结构体整体拷贝，调用方拿到的是一致的）。 */
void amr_motor_read_status(amr_motor_role_t role, amr_motor_status_t *out);

/* ------------------------------------------------------------------ */
/* 故障聚合（供 L4 fault_manager 取用，风格同 `module_ops_t`）          */
/* ------------------------------------------------------------------ */

/** 本层所有已启动节点的故障位之并。0 = 正常。只读，无副作用。 */
fault_bitmap_t amr_motor_get_fault(void);

/** 进入安全态：给所有已启动角色发 0。等价于 `amr_motor_all_stop()`。 */
void amr_motor_on_enter_safe(void);

#endif /* AMR_MOTOR_DEVICE_H */
