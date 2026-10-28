/**
 * @file    canopen.h
 * @brief   L1 CANopen 帧层契约 —— COB-ID 路由、SDO 客户端、TPDO2/心跳/EMCY 解析。
 *
 * ===========================================================================
 * 分层：本层认 COB-ID 与 PDO/SDO 语义，但不认识"电机"
 * ===========================================================================
 *
 *   做   ：COB-ID ↔ 节点/通道的换算；SDO 客户端（**仅加速传输**）；
 *          把 TPDO2 / 心跳 / EMCY 解成结构体并回调上层；超时与重试
 *   不做 ：任何"左轮 / 前进 / 使能 / 状态机"的业务含义 —— 那是 `motor_device`
 *
 * ⇒ **本层与下层的方向**：解析结果通过 **listener 回调**交给上层，
 *   本层不持有任何上层句柄（与 `device_if.h` 的「ops 表由上层绑定」同一条规矩）。
 *
 * ===========================================================================
 * ⚠️ 总线收发是**注入**的，不是直接调用 can_bus
 * ===========================================================================
 *
 *   `amr_can_bus_send()` 实现在 `drivers/can_bus/can_bus.c`，依赖 STM32 HAL，
 *   **进不了 PC 单测**（`amr_core` 禁止 HAL）。若本层直接调它，本层也就测不了 ——
 *   而本层要测的恰恰是最需要测的：**SDO 超时/重试/中止码**、**帧长与字节序**。
 *
 *   ⇒ 因此发送口以 `amr_canopen_bus_ops_t` 注入：
 *       目标：绑 `amr_can_bus_send`
 *       单测：绑一个把帧记进数组的假实现
 *   接收不走 ops：帧由任务从 CAN 环形缓冲取出后**逐帧喂** `amr_canopen_rx()`。
 *   （单消费者：环形缓冲已经约定了"只允许一个任务取"，这里沿用，不再加一层。）
 *
 * ===========================================================================
 * ⚠️ 只实现**加速传输（expedited，≤ 4 字节）**
 * ===========================================================================
 *
 *   本车要读写 8 个的对象全部 ≤ 4 字节（U16/I8/I32）⇒ 不需要分段/块传输。
 *   遇到 > 4 字节的请求，本层**明确返回 `AMR_ERR_UNSUPPORTED`**，
 *   不静默截断 —— 截断写进对象字典的值，会比"报错"晚很久才暴露。
 *
 * 依据：`docs/can-protocol.md` §2（COB-ID 分配）、§4（反馈帧格式）、
 *       §6.3.1（对象字典实测）、§6.3.2（**设定值只能走 RPDO3**）。
 */
#ifndef AMR_CANOPEN_H
#define AMR_CANOPEN_H

#include "amr_types.h"
#include "can_bus.h"

/* ------------------------------------------------------------------ */
/* COB-ID                                                              */
/* ------------------------------------------------------------------ */

/** 本车节点编号范围（node1/2 = 左右行走，node3/4 = 举升/托盘）。 */
#define AMR_CO_NODE_MIN   1u
#define AMR_CO_NODE_MAX   4u

/**
 * @brief COB-ID 换算。
 *
 * ⚠️ **`0x580`/`0x600` 的说法分"谁的角度"**：手册写的是
 *    「SDO 发送(服务器) 581H」/「SDO 接收(客户) 601H」—— 那是**驱动器**的收发。
 *    本机是客户：**发** `0x600+n`、**收** `0x580+n`。此处按**本机**视角命名，
 *    免得在实现里再翻一次方向。
 */
#define AMR_CO_COB_SDO_REQ(n)   (0x600u + (uint32_t)(n))  /**< 本机→驱动器（请求） */
#define AMR_CO_COB_SDO_RSP(n)   (0x580u + (uint32_t)(n))  /**< 驱动器→本机（响应） */
#define AMR_CO_COB_RPDO3(n)     (0x400u + (uint32_t)(n))  /**< 本机→驱动器：**目标速度 `0x60FF`** */
#define AMR_CO_COB_TPDO2(n)     (0x280u + (uint32_t)(n))  /**< 驱动器→本机：`0x6063` + `0x606C` */
#define AMR_CO_COB_EMCY(n)      (0x080u + (uint32_t)(n))
#define AMR_CO_COB_HB(n)        (0x700u + (uint32_t)(n))

/** 从 COB-ID 反解节点号；不属于该通道时返回 0（节点号从 1 起，故 0 即"无效"）。 */
uint8_t amr_canopen_node_of_rpd03(uint32_t cob_id);
uint8_t amr_canopen_node_of_tpdo2(uint32_t cob_id);
uint8_t amr_canopen_node_of_sdo_rsp(uint32_t cob_id);
uint8_t amr_canopen_node_of_hb(uint32_t cob_id);
uint8_t amr_canopen_node_of_emcy(uint32_t cob_id);

/* ------------------------------------------------------------------ */
/* 注入的总线发送口                                                    */
/* ------------------------------------------------------------------ */

typedef struct {
    /** 与 `amr_can_bus_send` 同签名同语义（非阻塞，满邮箱返回 AMR_ERR_BUSY）。 */
    amr_rc_t (*send)(uint32_t id, const uint8_t *data, uint8_t dlc);
    amr_can_tx_result_t (*send_pair)(const amr_can_frame_t frames[2]);
    amr_can_tx_result_t (*send_result)(uint32_t id, const uint8_t *data, uint8_t dlc);
} amr_canopen_bus_ops_t;

/**
 * @brief 初始化并绑定发送口。
 *
 * @param bus 发送实现；为 NULL 时本层仍可解析（单测用），但**发不出任何帧**
 *
 * 幂等：重复调用会清空所有待完成的 SDO 作业与统计。
 */
void amr_canopen_init(const amr_canopen_bus_ops_t *bus);

/* ------------------------------------------------------------------ */
/* 上行通知（本层 → 上层）                                             */
/* ------------------------------------------------------------------ */

/** TPDO2 解析结果。字段划分来自对象字典实测（§6.3.1），不是推测。 */
typedef struct {
    int32_t position_inc;  /**< `0x6063` 实际位置，inc（**电机轴**，65536 = 1 转） */
    int32_t velocity;      /**< `0x606C` 实际速度，**与指令同标度**（2^20 / 电机转） */
} amr_canopen_feedback_t;

typedef struct {
    /** TPDO2 到达。⚠️ node1/2 **静止时完全不发**（§5），沉默 ≠ 离线。 */
    void (*on_feedback)(uint8_t node, const amr_canopen_feedback_t *fb,
                        amr_time_us_t now);
    /**
     * 心跳到达。
     *
     * ⚠️ **2026-10-08 更正**：这里原文写"心跳是 node1/2 唯一可靠的在线依据（§5）"，
     *    而只读 OD 探针 + 连续多轮观察实测：**四台驱动器都不发心跳**
     *    （`[amr]` 行的 `hb=` 恒为 0）。
     *
     *    实际在线判据是 `motor_device` 的 `last_alive` ——
     *    **SDO 响应 / TPDO2 / 心跳，任一**：
     *      · node1/2 静止时不发 TPDO2 ⇒ 靠 **500 ms 一次的 SDO 健康读**维持在线；
     *      · node3/4 反而靠 TPDO2（@100 Hz）自证在线。
     *    ⇒ 排查"某台显示离线"时，先看它**有没有被问过话**，而不是等心跳。
     *    依据：`docs/can-protocol.md` §6.3.7。
     */
    void (*on_heartbeat)(uint8_t node, uint8_t state, amr_time_us_t now);
    /** EMCY 到达（DLC 8：错误码 2 + 错误寄存器 1 + 厂商自定义 5）。 */
    void (*on_emcy)(uint8_t node, const uint8_t data[8], amr_time_us_t now);
    /** SDO 作业结束（成功或失败）时回调，免上层轮询。可缺省。 */
    void (*on_sdo_done)(uint8_t node);
} amr_canopen_listener_t;

/** 绑定上行回调。传 NULL 或全零表即解绑。回调一律在 `amr_canopen_rx/update` 里同步调用。 */
void amr_canopen_set_listener(const amr_canopen_listener_t *listener);

/* ------------------------------------------------------------------ */
/* 下行：RPDO3（唯一能真正驱动电机的通道）                             */
/* ------------------------------------------------------------------ */

/**
 * @brief 发一帧 RPDO3（目标速度 `0x60FF`）。
 *
 * ⚠️ **这是唯一有效的速度通道**（§6.3.2 实测）：SDO 写 `0x60FF` 会**被驱动器接受、
 *    随即被 RPDO3 接收缓冲的 0 覆盖**。所以"写进去成功"不代表"电机收到"。
 *
 * ⚠️ **发送是幂等覆盖，不是排队**：驱动器收到即替换当前设定值。
 *    ⇒ 要让电机停，**必须显式发 0**；"不发了"等于"保持上一次的值"。
 *    安全链路上的停机必须走这里，不能靠"停止发送"。
 *
 * @param node  1..4
 * @param value 目标速度（驱动器单位；**本层不做任何符号映射**）
 * @return `AMR_OK` / `AMR_ERR_PARAM` / `AMR_ERR_NOT_READY`（未绑发送口）/
 *         `AMR_ERR_BUSY`（邮箱满，由调用方决定重发或计数）
 */
amr_rc_t amr_canopen_send_target(uint8_t node, int32_t value);
amr_rc_t amr_canopen_send_target_pair(uint8_t node_a, int32_t value_a,
                                    uint8_t node_b, int32_t value_b);
bool amr_canopen_sdo_deferred(uint8_t node);

/* ------------------------------------------------------------------ */
/* SDO 客户端                                                          */
/* ------------------------------------------------------------------ */

/** 每个节点同时只允许一个在途作业（写多对象靠上层排队 —— 上层本来就有时序要求）。 */
typedef enum {
    AMR_CO_SDO_IDLE = 0,  /**< 无作业                                  */
    AMR_CO_SDO_BUSY,      /**< 已发出，等响应                          */
    AMR_CO_SDO_DONE,      /**< 成功；读的结果用 `result()` 取          */
    AMR_CO_SDO_ERROR      /**< 超时 / 中止 / 帧非法；可查中止码        */
} amr_canopen_sdo_state_t;

/** 从站中止码（`0x80` 响应里的 4 字节）中本层会自造的三个。 */
#define AMR_CO_SDO_ABORT_TIMEOUT   0x00000001u  /**< 无响应（自造，非标准码） */
#define AMR_CO_SDO_ABORT_BAD_FRAME 0x00000002u  /**< 响应帧格式/长度不符（自造）*/
#define AMR_CO_SDO_ABORT_NO_SLOT   0x00000003u  /**< 该节点已有在途作业（自造）*/

/**
 * @brief 自造中止码与**驱动器所给**中止码的分界。
 *
 * ⚠️ 这个分界不是装饰，它区分了**完全相反**的两件事：
 *      `<  本值` ⇒ 是**本层自己造的**（超时 / 帧非法）⇒ **驱动器根本没回话**
 *      `>= 本值` ⇒ 是驱动器/协议回的 `0x80` ⇒ **驱动器确实答了**
 *    CiA301 的标准中止码都远大于 0x100（如 `0x06010002`），
 *    本层自造的三个取 1/2/3，两者不会撞。
 *
 *   ⇒ 上层问"这台还活着吗"时，**必须**用这个分界，不能只看"有没有拿到结果"：
 *     "拿到结果"也可能是超时 ✓ —— 那是**没答**，不是答了。
 */
#define AMR_CO_SDO_ABORT_REMOTE_MIN  0x00000100u

/**
 * @brief 发起一次 SDO 写（加速传输，size ∈ {1,2,4}）。
 *
 * 非阻塞：函数返回 `AMR_OK` **只表示作业已受理**，不代表驱动器已接受
 * —— 这条在本项目有实测代价：「被接受 ≠ 生效」（§6.3.2 / §6.3.5）。
 * 结果用 `amr_canopen_sdo_state()` 查（或 `on_sdo_done` 回调）。
 *
 * @param now 调用时刻，用于超时判定（由调用方传入，本层不自己取时钟）
 * @return `AMR_OK` / `AMR_ERR_PARAM`（节点或 size 非法）/
 *         `AMR_ERR_NOT_READY`（未绑发送口）/ `AMR_ERR_BUSY`（该节点已有在途作业）
 */
amr_rc_t amr_canopen_sdo_write_u32(uint8_t node, uint16_t index, uint8_t sub,
                                   uint32_t value, uint8_t size,
                                   amr_time_us_t now);

/** @brief 发起一次 SDO 读（加速传输）。语义同 `amr_canopen_sdo_write_u32`。 */
amr_rc_t amr_canopen_sdo_read_u32(uint8_t node, uint16_t index, uint8_t sub,
                                  amr_time_us_t now);

/** @brief 查在场作业状态。 */
amr_canopen_sdo_state_t amr_canopen_sdo_state(uint8_t node);

/**
 * @brief 取作业结果并**清为 IDLE**（一次消费）。
 *
 * @param node      1..4
 * @param out_value [out] 读：读到的原始字节按**零扩展**成 32 位
 *                        （**有符号解释由调用方按对象类型做**，如 `(int8_t)v`）；
 *                        写：回读无意义，置 0。可为 NULL。
 * @param out_size  [out] 读：有效字节数 1/2/4；写：发出的字节数。可为 NULL。
 * @param out_abort [out] 失败时的中止码（见 `AMR_CO_SDO_ABORT_*`）。可为 NULL。
 * @return `AMR_OK`（本次消费成功，**不代表作业成功** —— 看 `out_abort` 是否为 0）
 *         / `AMR_ERR_STATE`（当前不是 DONE/ERROR，无结果可取）
 */
amr_rc_t amr_canopen_sdo_take_result(uint8_t node, int32_t *out_value,
                                     uint8_t *out_size, uint32_t *out_abort);

/* ------------------------------------------------------------------ */
/* 驱动                                                                */
/* ------------------------------------------------------------------ */

/** @brief 喂入一帧（由 `AMR_WD_CANOPEN` 出队后逐帧调用；任务上下文）。 */
void amr_canopen_rx(const amr_can_frame_t *frame, amr_time_us_t now);

/**
 * @brief 周期推进：SDO 超时判定与重试。**不得阻塞**，内部无循环等待。
 *
 * 建议 1 ms 调用（与 CANopen 任务的节拍一致）：SDO 超时按此粒度推进。
 */
void amr_canopen_update(amr_time_us_t now);

/* ------------------------------------------------------------------ */
/* 诊断                                                                */
/* ------------------------------------------------------------------ */

typedef struct {
    uint32_t rx_routed;    /**< 已路由（对上号的）帧数            */
    uint32_t rx_unknown;   /**< COB-ID 未对上号的帧数（**非零值得查**） */
    uint32_t target_tx;    /**< RPDO3 交给发送口的帧数            */
    uint32_t target_fail;  /**< RPDO3 发送失败次数（邮箱满等）    */
    uint32_t sdo_started;  /**< 发出的 SDO 请求数                 */
    uint32_t sdo_ok;       /**< 得到成功响应的次数                */
    uint32_t sdo_abort;    /**< 收到中止响应 / 响应非法的次数      */
    uint32_t sdo_timeout;  /**< 超时次数（含重试后仍失败）         */
    uint32_t sdo_retry;    /**< 重发次数                          */
} amr_canopen_stats_t;

void amr_canopen_get_stats(amr_canopen_stats_t *out);

#define AMR_CO_TARGET_FAIL_HISTORY 4u
typedef struct {
    uint32_t seq;
    uint8_t node;
    bool stamp_valid;
    bool deferred;
    amr_rc_t rc;
    int32_t value;
    amr_time_us_t stamp;
} amr_co_target_failure_t;
typedef struct {
    uint32_t total;
    uint32_t busy;
    uint32_t other;
    uint32_t by_node[AMR_CO_NODE_MAX];
    amr_co_target_failure_t history[AMR_CO_TARGET_FAIL_HISTORY];
} amr_co_target_diag_t;
/** 启动前注入非阻塞单调时钟；NULL表示时间戳不可用。 */
void amr_canopen_set_diag_clock(amr_time_us_t (*clock_now)(void));
/** 原子读取失败记录；仅诊断，不改变发送或重试策略。 */
void amr_canopen_get_target_diag(amr_co_target_diag_t *out);

#endif /* AMR_CANOPEN_H */
