/**
 * @file    can_bus.c
 * @brief   L1 CAN 总线的 HAL 实现（**只在目标端编译**）。
 *
 * 契约、位定时推导与分层边界见 interfaces/can_bus.h。
 * 引脚（PB8 = CAN1_RX / PB9 = CAN1_TX，板载收发器 TJA1042）依据
 * `hardware-resource-requirements.md` 附录 C.2「其他板载占用」。
 *
 * ===========================================================================
 * 为什么中断里只搬数据，不做解析
 * ===========================================================================
 *
 * 本车实测总线 697 帧/s（`docs/can-protocol.md` §1），运动中更高，而每帧只有
 * 8 字节。**在中断里解析的收益为零，风险却很实在**：解析一旦阻塞或出错，
 * 整条总线连同更高优先级的安全环一起失去实时性。
 *
 * 所以这里只做「取帧 → 入队」，判断全部留给任务侧。这是
 * `DEVELOPMENT_GUIDE.md` 5.2 四条禁令（ISR 只搬数据/置标志）的直接落地。
 *
 * ===========================================================================
 * 环形缓冲满时丢**新**帧 —— 与 log_service 的策略故意相反
 * ===========================================================================
 *
 *   · 日志：旧记录是历史，新记录更重要          → 满了**覆盖最旧**
 *   · CAN 帧：旧帧是「还没被消费的当前状态」     → 满了**丢弃新帧**
 *
 * 覆盖旧帧等于**凭空伪造一个「电机状态没有跳变」的假象**，比丢新帧危险得多。
 * 两者的共同点是都把丢弃**计数并暴露**（`rx_dropped`），不做静默丢弃。
 */
#include "can_bus.h"
#include "critical.h"
#include "can_tx_gate.h"
#include "target_submit_trace.h"

#include "stm32f4xx_hal.h"

/* ------------------------------------------------------------------ */
/* 环形缓冲                                                            */
/*                                                                     */
/* 长度取 2 的幂，用掩码代替取模 —— ISR 里不做除法。                    */
/* 容量实际是 LEN-1 = 31 帧（head==tail 表示空，故必然空一格）。        */
/* ------------------------------------------------------------------ */

#define AMR_CAN_RING_LEN   32u
#define AMR_CAN_RING_MASK  (AMR_CAN_RING_LEN - 1u)

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

static CAN_HandleTypeDef s_hcan;
static bool              s_ready;

static amr_can_frame_t   s_ring[AMR_CAN_RING_LEN];
static volatile uint32_t s_head;   /**< 生产者（ISR）写        */
static volatile uint32_t s_tail;   /**< 消费者（任务）写       */

static amr_can_stats_t   s_stats;
static amr_can_tx_failure_t s_tx_failure;
static amr_can_tx_gate_t s_tx_gate;
static amr_can_target_submit_t s_target_submit;
static amr_time_us_t (*s_target_clock)(void);

/** dlc=0 时代替 NULL 传给 HAL 的哑指针，避免在库内部空指针解引用。 */

/* ------------------------------------------------------------------ */
/* 验收滤波器                                                          */
/*                                                                     */
/* 只放行本车总线上**确实会用到**的四组 ID（依据 docs/can-protocol.md §2）。*/
/* 32 位掩码模式下一个过滤器组就能覆盖一段连续 ID，故 mask 取 0x780 —— */
/* 即「高 4 位必须匹配，其余任意」。                                   */
/*                                                                     */
/* ⚠️ 全部投到 FIFO0：本驱动只从 FIFO0 取帧（见下面的回调）。            */
/*    若将来要按 ID 分流到两个 FIFO，这里和回调都得改。                 */
/* ------------------------------------------------------------------ */

/**
 * ⚠️ **临时开关：把所有标准帧都放进来（bring-up 用）。**
 *
 * 起因（2026-10-08 台架）：按上面的四组 ID 收，板上只看到 8 帧，而 CAN 分析仪
 * 同时看到 51 帧。**差的那些不是丢了，是被这里拒了** —— 抓包显示总线上还有
 * `0x181~0x184`（TPDO1）与 `0x381~0x384`（TPDO3），而这两组不在白名单里。
 *
 * ⇒ 排查"总线为什么不说话"时，**窄滤波会把"我没听"伪装成"它没说"**。
 *    这是最容易走错的一步，所以 bring-up 阶段先全通，用软件侧统计
 *    （app/tasks.c 的 `[can]` 直方图）看清总线上到底有什么，
 *    等 CANopen 实现落地、确实需要硬件分流时再收回白名单。
 *
 * ⚠️ 收回时**不要直接删这一条**：白名单那四组也要重新核对一遍 ——
 *    本车实测存在 `0x18x`/`0x38x`，将来用不用它们要看 PDO 映射的最终结论。
 */
#define AMR_CAN_ACCEPT_ALL   1u

static const struct {
    uint16_t id;      /**< 期望 ID（高 4 位有效） */
    uint16_t mask;    /**< 0x780 = 只比高 4 位；0 = 全通 */
} s_filter[] = {
#if AMR_CAN_ACCEPT_ALL
    { 0x000u, 0x000u },   /* mask=0 ⇒ 全部放行（bring-up，见上面的说明）      */
#endif
    { 0x280u, 0x780u },   /* TPDO2 反馈  0x281~0x284（四台电机的实际位置+速度） */
    { 0x700u, 0x780u },   /* Heartbeat   0x701~0x704                           */
    { 0x580u, 0x780u },   /* SDO 响应    0x581~0x5FF（读 0x6041 状态字要用）     */
    { 0x080u, 0x780u },   /* EMCY        0x081~0x0FF                           */
};

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */

amr_rc_t amr_can_bus_init(void)
{
    const unsigned n = (unsigned)(sizeof(s_filter) / sizeof(s_filter[0]));
    unsigned i;

    /* 先置为不可用：中途任何一步失败，is_ready() 都必须如实回答 false。 */
    s_ready = false;

    s_hcan.Instance = CAN1;

    /* 位定时：3.5 MHz / 14 tq = 250 kbit/s @ 采样点 85.7%。
       推导与"为什么不是 87.5%"见 interfaces/can_bus.h —— 改前先读那段。 */
    s_hcan.Init.Prescaler          = 12u;
    s_hcan.Init.Mode               = CAN_MODE_NORMAL;
    s_hcan.Init.SyncJumpWidth      = CAN_SJW_1TQ;
    s_hcan.Init.TimeSeg1           = CAN_BS1_11TQ;
    s_hcan.Init.TimeSeg2           = CAN_BS2_2TQ;
    s_hcan.Init.TimeTriggeredMode  = DISABLE;

    /* 自动 bus-off 管理：出错后自行恢复。
       本车四台电机**共用一条 CAN1**，bus-off 不自动恢复等于整车失去电机 ——
       而这个模块没有能力自己决定"何时重挂"，交给硬件是最稳的。 */
    s_hcan.Init.AutoBusOff         = ENABLE;
    s_hcan.Init.AutoWakeUp         = DISABLE;

    /* 自动重传：失败帧由硬件在总线空闲时重发，避免上层重发逻辑与
       CANopen 的 NMT/心跳语义打架。 */
    s_hcan.Init.AutoRetransmission = ENABLE;

    /* FIFO 不锁定：满了就让新帧覆盖最旧 —— 注意这只影响**硬件 FIFO（3 格）**，
       与上面软件环形缓冲的"丢新帧"是两层不同的取舍：
       硬件那 3 格是毫秒级暂存，被覆盖的帧几乎必然已被 ISR 取走。 */
    s_hcan.Init.ReceiveFifoLocked  = DISABLE;

    s_hcan.Init.TransmitFifoPriority = DISABLE;

    if (HAL_CAN_Init(&s_hcan) != HAL_OK) {
        return AMR_ERR_IO;
    }

    /* 清空环形缓冲与统计：重复 init（例如将来做总线恢复）必须是干净的。 */
    s_head = 0u;
    s_tail = 0u;
    s_stats.rx_frames  = 0u;
    s_stats.rx_dropped = 0u;
    s_stats.tx_frames  = 0u;
    s_stats.tx_failed  = 0u;
    s_stats.tx_deferred = 0u;
    s_tx_failure = (amr_can_tx_failure_t){0};
    s_tx_gate = (amr_can_tx_gate_t){0};
    s_stats.errors     = 0u;
    s_stats.busoff     = 0u;

    for (i = 0u; i < n; i++) {
        CAN_FilterTypeDef f = {0};

        /* 32 位掩码模式下标准帧 ID 落在 [31:21]，对应 FilterIdHigh 的 [15:5]，
           故整体左移 5 位；低 16 位留给扩展帧/IDE/RTR，本车用不到，置 0。 */
        f.FilterIdHigh         = (uint16_t)(s_filter[i].id << 5);
        f.FilterIdLow          = 0x0000u;
        f.FilterMaskIdHigh     = (uint16_t)(s_filter[i].mask << 5);
        f.FilterMaskIdLow      = 0x0000u;
        f.FilterFIFOAssignment = CAN_RX_FIFO0;
        f.FilterBank           = (uint32_t)i;
        f.FilterMode           = CAN_FILTERMODE_IDMASK;
        f.FilterScale          = CAN_FILTERSCALE_32BIT;
        f.FilterActivation     = ENABLE;
        /* 本板只有一路 CAN，不涉及 CAN1/CAN2 的过滤器组划分。 */
        f.SlaveStartFilterBank = 0u;

        if (HAL_CAN_ConfigFilter(&s_hcan, &f) != HAL_OK) {
            return AMR_ERR_IO;
        }
    }

    if (HAL_CAN_Start(&s_hcan) != HAL_OK) {
        return AMR_ERR_IO;
    }

    /* 开中断：收帧 + 错误告警/被动/bus-off。
       错误类中断不需要我们做任何恢复动作（AutoBusOff 已开），
       但**必须收下并计数** —— 否则总线悄悄进入错误被动、帧开始丢，
       而诊断行上什么都看不出来。 */
    if (HAL_CAN_ActivateNotification(&s_hcan,
            CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_ERROR_WARNING |
            CAN_IT_ERROR_PASSIVE | CAN_IT_BUSOFF) != HAL_OK) {
        return AMR_ERR_IO;
    }

    s_ready = true;
    return AMR_OK;
}

bool amr_can_bus_is_ready(void)
{
    return s_ready;
}

/* ------------------------------------------------------------------ */
/* 发送                                                                */
/* ------------------------------------------------------------------ */

static amr_rc_t submit_frame(const amr_can_frame_t *frame)
{
    CAN_TxHeaderTypeDef h;
    uint32_t            mailbox;

    h.StdId  = frame->id;
    h.ExtId  = 0u;
    h.IDE    = CAN_ID_STD;
    h.RTR    = CAN_RTR_DATA;
    h.DLC    = frame->dlc;
    h.TransmitGlobalTime = DISABLE;

    /* HAL reads all eight bytes even when DLC is shorter. frame owns all eight. */
    const HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(&s_hcan, &h, (uint8_t *)frame->data, &mailbox);
    if (status != HAL_OK) {
        /* HAL添加消息失败（可能邮箱满）。保留既有BUSY返回策略，不阻塞等待。
           具体HAL结果另记，不能仅凭BUSY断言邮箱满。调用方跑在5ms控制环里，
           在这里等会把整个环拖死（见 interfaces/can_bus.h 的说明）。 */
        s_stats.tx_failed++;
        const uint32_t error_code = HAL_CAN_GetError(&s_hcan);
        const uint32_t free_mailboxes = HAL_CAN_GetTxMailboxesFreeLevel(&s_hcan);
        const uint32_t tsr = s_hcan.Instance->TSR;
        const uint32_t esr = s_hcan.Instance->ESR;
        amr_critical_enter();
        s_tx_failure.seq++;
        s_tx_failure.id = frame->id;
        s_tx_failure.hal_status = (uint32_t)status;
        s_tx_failure.error_code = error_code;
        s_tx_failure.free_mailboxes = free_mailboxes;
        s_tx_failure.tsr = tsr;
        s_tx_failure.esr = esr;
        amr_critical_exit();
        return AMR_ERR_BUSY;
    }

    s_stats.tx_frames++;
#if (defined(AMR_ENABLE_WHEEL_TRACE) && AMR_ENABLE_WHEEL_TRACE) || \
    (defined(AMR_ENABLE_TARGET_SUBMIT_TRACE) && AMR_ENABLE_TARGET_SUBMIT_TRACE)
    if (frame->id >= 0x401u && frame->id <= 0x404u && frame->dlc == 4u) {
        const unsigned index = frame->id - 0x401u;
        const uint32_t raw = (uint32_t)frame->data[0] | ((uint32_t)frame->data[1] << 8u) |
            ((uint32_t)frame->data[2] << 16u) | ((uint32_t)frame->data[3] << 24u);
        /* Caller holds the gate critical section. Failed HAL calls never reach here. */
        amr_target_submit_record(&s_target_submit,index,(int32_t)raw,
                                s_target_clock != NULL ? s_target_clock() : 0u);
    }
#endif
    return AMR_OK;
}

static bool tx_ready(void) { return s_ready; }
static uint32_t tx_free(void) { return HAL_CAN_GetTxMailboxesFreeLevel(&s_hcan); }
static amr_can_tx_ops_t s_tx_ops = {.ready=tx_ready, .free_slots=tx_free, .submit=submit_frame};

void amr_can_bus_set_tx_clock(amr_time_us_t (*clock_us)(void))
{
    s_tx_ops.clock_us = clock_us;
    s_target_clock = clock_us;
    s_target_submit = (amr_can_target_submit_t){0};
    s_tx_gate = (amr_can_tx_gate_t){0};
}

static amr_can_tx_result_t submit_group(const amr_can_frame_t *frames, unsigned count)
{
    const amr_can_tx_result_t result = amr_can_tx_submit(frames, count, &s_tx_ops, &s_tx_gate);
    if (result.deferred) {
        amr_critical_enter();
        s_stats.tx_deferred++;
        amr_critical_exit();
    }
    return result;
}

amr_can_tx_result_t amr_can_bus_send_result(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    if ((id > AMR_CAN_STD_ID_MAX) || (dlc > AMR_CAN_DLC_MAX) ||
        ((dlc > 0u) && data == NULL)) {
        return (amr_can_tx_result_t){AMR_ERR_PARAM,0u,false};
    }
    amr_can_frame_t frame = {0};
    frame.id = id;
    frame.dlc = dlc;
    for (unsigned i = 0u; i < dlc; ++i) { frame.data[i] = data[i]; }
    return submit_group(&frame, 1u);
}

amr_rc_t amr_can_bus_send(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    return amr_can_bus_send_result(id,data,dlc).rc;
}

amr_can_tx_result_t amr_can_bus_send_pair(const amr_can_frame_t frames[2])
{
    return submit_group(frames, 2u);
}

/* ------------------------------------------------------------------ */
/* 接收（任务侧）                                                      */
/* ------------------------------------------------------------------ */

bool amr_can_bus_recv(amr_can_frame_t *out)
{
    const uint32_t tail = s_tail;

    if (out == NULL) {
        return false;
    }
    if (tail == s_head) {
        return false;                     /* 空 */
    }

    *out   = s_ring[tail & AMR_CAN_RING_MASK];
    s_tail = tail + 1u;                   /* 读走之后才推进：单消费者 */
    return true;
}

void amr_can_bus_get_target_submit(amr_can_target_submit_t *out)
{
    if (out == NULL) { return; }
    amr_critical_enter();
    *out = s_target_submit;
    amr_critical_exit();
}

void amr_can_bus_get_tx_failure(amr_can_tx_failure_t *out)
{
    if (out == NULL) { return; }
    amr_critical_enter();
    *out = s_tx_failure;
    amr_critical_exit();
}

void amr_can_bus_get_stats(amr_can_stats_t *out)
{
    if (out == NULL) {
        return;
    }

    /* 不加临界区：本结构只用于诊断，各字段来自 ISR 与任务的自增，
       读取瞬间可能落在不同时刻 —— 对"一行诊断"无影响。
       若将来要用它做判断，那时再加（见 interfaces/can_bus.h）。 */
    *out = s_stats;
}

/* ------------------------------------------------------------------ */
/* 接收（中断侧）                                                      */
/* ------------------------------------------------------------------ */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    amr_can_frame_t f;
    CAN_RxHeaderTypeDef h;

    if (hcan != &s_hcan) {
        return;
    }

    /* 一次触发把 FIFO 里的帧全部搬走：每触发只取一帧的话，高帧率下会
       反复进出中断（本车 697 帧/s，运动中更高）。FIFO 只有 3 格，循环有界。 */
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0u) {
        const uint32_t next = s_head + 1u;

        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &h, f.data) != HAL_OK) {
            break;
        }

        f.id  = h.StdId;
        f.dlc = (uint8_t)h.DLC;

        if ((next - s_tail) >= AMR_CAN_RING_LEN) {
            /* 满：丢新帧，不覆盖旧帧（理由见文件头）。 */
            s_stats.rx_dropped++;
            continue;
        }

        s_ring[next & AMR_CAN_RING_MASK] = f;
        s_head = next;
        s_stats.rx_frames++;
    }
}

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
    const uint32_t err = HAL_CAN_GetError(hcan);

    if (hcan != &s_hcan) {
        return;
    }

    s_stats.errors++;

    /* bus-off 单独计数：它意味着节点已脱离总线，与"偶发错误"完全不同量级。
       恢复由 AutoBusOff 负责，我们只负责**让它可见**。 */
    if ((err & HAL_CAN_ERROR_BOF) != 0u) {
        s_stats.busoff++;
    }
}

void amr_can_bus_irq_handler(void)
{
    HAL_CAN_IRQHandler(&s_hcan);
}
