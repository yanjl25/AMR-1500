/**
 * @file    can_bus.h
 * @brief   L1 CAN 总线契约 —— 裸帧收发与总线统计（**不含任何 CANopen 语义**）。
 *
 * ===========================================================================
 * 分层：本层只搬帧，不认语义
 * ===========================================================================
 *
 *   做   ：CAN1 外设初始化、裸帧收发、总线错误计数
 *   不做 ：COB-ID 语义、PDO 映射、NMT 状态机、节点在线判定
 *
 * 后四者属于 `canopen_stack` 与 `motor_device`（里程碑 M3/M4）。本层只认「11 位 ID + 8 字节」，
 * 于是 CANopen 栈怎么换、换成什么，这里都不用动 —— 与 safety_io 只读写一个
 * 字节掩码是同一个思路：**把易变的部分留在上层，把硬件的部分压到最薄**。
 *
 * ===========================================================================
 * ⚠️ 位定时：改之前先算，算错的表现是「总线完全静默、连错误帧都没有」
 * ===========================================================================
 *
 *   APB1 = 42 MHz（HCLK 168 MHz / 4，见 app/main.c 的 SystemClock_Config）
 *   Prescaler = 12  ⇒  CAN 时钟 = 42 / 12 = 3.5 MHz
 *   1 + TS1(11) + TS2(2) = 14 tq  ⇒  3.5 MHz / 14 = **250 kbit/s** ✅
 *   采样点 = (1 + 11) / 14 = **85.7%**
 *
 * 波特率依据 `docs/can-protocol.md` §1（**2026-09-24 实测 250 kbit/s**，
 * 推翻了手册写的 500 k；上层 `hardware-resource-requirements.md` 3.1 有完整沿革）。
 *
 * ⚠️ **采样点取不到教科书上的 87.5%，这是 42 MHz 决定的，不是疏漏。**
 *    要凑出标准采样点，总线时钟须能让 14 tq 与 87.5% 同时成立；
 *    42 MHz 可整除出来的候选只有 3.5 MHz（14 tq）/ 2 MHz（8 tq）等几个，
 *    14 tq 下 TS1 取不到整数。85.7% 仍落在 CAN 惯例区间（75%~87.5%）内，
 *    且比 8 tq 有更细的相位分辨率。
 *
 * ⚠️ **APB1 时钟若变（改 PLL / 改分频），上面三个数必须重算。**
 *    最省事的验算：`3.5 MHz / 250 kHz = 14`，即 14 tq；
 *    只改 Prescaler 会让波特率变，只改 TS1/TS2 会让**采样点**变。
 *
 * ===========================================================================
 * 中断优先级
 * ===========================================================================
 *
 * 本层的 ISR **不调用任何 FreeRTOS API**（只往环形缓冲里搬数据），
 * 但仍按 platform/stm32f4xx_hal_msp.c 的约定把抢占优先级设为 5
 * （= `configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY`），与 ETH 一致 ——
 * 少一个「这里为什么和别处不一样」的疑问。将来若要在 ISR 里发通知，
 * 这个优先级**已经是对的**，不用再想。
 *
 * ===========================================================================
 * 接收路径：ISR 入队，任务出队
 * ===========================================================================
 *
 *   中断（优先级 5）        环形缓冲（32 帧）           任务
 *   取帧 ──────────────────► 入队 ──────────────────► amr_can_bus_recv()
 *   满则丢新帧 + 计数                                  AMR_WD_CANOPEN，1 ms
 *
 * 单生产者（ISR）单消费者（任务），无锁。
 */
#ifndef AMR_CAN_BUS_H
#define AMR_CAN_BUS_H

#include "amr_types.h"

/** 单帧最大数据长度。CAN 标准帧即 8，不做 CAN FD。 */
#define AMR_CAN_DLC_MAX   8u

/** 标准帧 11 位 ID 上限；本车未观察到扩展帧（`docs/can-protocol.md` §1）。 */
#define AMR_CAN_STD_ID_MAX  0x7FFu

/** 一帧原始报文 —— 刻意不含时间戳、序号等派生素材。 */
typedef struct {
    uint32_t id;                    /**< 11 位标准帧 ID                */
    uint8_t  dlc;                   /**< 数据长度 0~8                  */
    uint8_t  data[AMR_CAN_DLC_MAX]; /**< 未用到的字节为 0，不做保留     */
} amr_can_frame_t;

typedef struct {
    amr_rc_t rc;
    uint8_t submitted; /**< bit0/1：对应帧已交给硬件发送口 */
    bool deferred;    /**< 邮箱预留门禁拒绝，没有调用HAL提交 */
} amr_can_tx_result_t;

/**
 * @brief 总线统计（只用于诊断，**不做原子快照**）。
 *
 * 各字段由 ISR 与任务分别自增，读取瞬间可能落在不同时刻 —— 对「一行诊断」
 * 而言无影响，故不加临界区。若哪天要用它做判断，那才需要重新考虑。
 */
typedef struct {
    uint32_t rx_frames;   /**< 已入队的帧数                              */
    uint32_t rx_dropped;  /**< 因环形缓冲满而**丢弃**的帧数（>0 即任务侧太慢） */
    uint32_t tx_frames;   /**< 成功交给发送邮箱的帧数                    */
    uint32_t tx_failed;   /**< HAL添加发送消息失败次数（不只邮箱满）     */
    uint32_t tx_deferred; /**< 邮箱预留门禁拒绝次数；不同于HAL失败 */
    uint32_t errors;      /**< HAL 错误回调次数（含仲裁丢失、格式错误等）*/
    uint32_t busoff;      /**< 进入 bus-off 的次数（已开自动恢复）       */
} amr_can_stats_t;

/**
 * @brief 初始化 CAN1 并启动总线。
 *
 * 引脚（PB8/PB9）与中断在 `HAL_CAN_MspInit()` 里配置，见
 * platform/stm32f4xx_hal_msp.c。**本函数不含任何阻塞等待**。
 *
 * @return AMR_OK        已启动
 *         AMR_ERR_IO    HAL 初始化或启动失败（此时 is_ready() 为 false）
 *
 * ⚠️ 调用方必须容忍失败：CAN 是通道不是安全功能。上电早于它的 BMS 保持回路
 *    已经保住了供电，这里失败最差是「电机不可用」，不该连带整车下电。
 */
amr_rc_t amr_can_bus_init(void);

/** @brief 总线是否已启动。发送/接收前无需检查，内部已判。 */
bool amr_can_bus_is_ready(void);

/**
 * @brief 发送一帧标准帧。**非阻塞**。
 *
 * @param id   11 位标准 ID
 * @param data 数据指针；dlc=0 时可为 NULL
 * @param dlc  0~8
 * @return AMR_OK         已放进发送邮箱（**不代表已上线**）
 *         AMR_ERR_BUSY   发送门禁延后，或HAL添加发送消息失败
 *         AMR_ERR_NOT_READY 总线未启动
 *         AMR_ERR_PARAM  id 越界 / dlc > 8 / data 为 NULL（dlc>0 时）
 *
 * ⚠️ **邮箱满时返回 AMR_ERR_BUSY，不阻塞等待。** 调用方（`chassis_control`，
 *    里程碑 M4）跑在 5 ms 控制环里，在这里等会把整个环拖死；
 *    宁可让它看到失败并按自己的策略处理（丢帧 / 降级 / 报警）。
 */
amr_rc_t amr_can_bus_send(uint32_t id, const uint8_t *data, uint8_t dlc);
amr_can_tx_result_t amr_can_bus_send_result(uint32_t id, const uint8_t *data, uint8_t dlc);
/** 两侧RPDO即时批量提交；容量不足时一帧都不提交，不排队。
 * HAL异常仍可能只提交一侧，submitted位图如实返回；成功不代表已上线。
 */
amr_can_tx_result_t amr_can_bus_send_pair(const amr_can_frame_t frames[2]);
/** 启动前注入单调时钟，用于最长10ms的批量提交临时预留。 */
void amr_can_bus_set_tx_clock(amr_time_us_t (*clock_us)(void));

/**
 * @brief 取出一帧（任务上下文调用）。
 *
 * @return true 取到了，out 已填好；false 队列空
 *
 * 单消费者：**只允许一个任务调用**。
 */
bool amr_can_bus_recv(amr_can_frame_t *out);

/**
 * @brief 取一份统计快照（任务上下文调用，不可在 ISR 里调）。
 */
void amr_can_bus_get_stats(amr_can_stats_t *out);

typedef struct {
    uint32_t seq, id, hal_status, error_code;
    uint32_t free_mailboxes, tsr, esr;
} amr_can_tx_failure_t;
/** 最近一次HAL发送失败后的快照；错误码可能包含HAL累积错误。 */
void amr_can_bus_get_tx_failure(amr_can_tx_failure_t *out);

typedef struct {
    uint32_t valid_mask;
    int32_t value[4];
    amr_time_us_t at[4];
    uint32_t count[4];
    amr_time_us_t zero_at[4]; /**< Latest nonzero-to-zero HAL-success transition. */
    uint32_t zero_count[4];
} amr_can_target_submit_t;
/** Diagnostic-build RPDO3 HAL-success history; mailbox admission, not bus ACK.
 * Invalid unless AMR_ENABLE_WHEEL_TRACE or AMR_ENABLE_TARGET_SUBMIT_TRACE is on.
 * Records successful HAL admission from every target-sending path, not bus ACK. */
void amr_can_bus_get_target_submit(amr_can_target_submit_t *out);

/**
 * @brief 中断入口 —— 由 platform/stm32f4xx_it.c 的 CAN1_RX0/SCE 转发。
 *
 * it.c 之所以不直接调 HAL_CAN_IRQHandler()：句柄 `hcan` 属于本驱动，
 * it.c 不该知道它。这样以后换 CAN 实例、加第二路，it.c 一行都不用改。
 */
void amr_can_bus_irq_handler(void);

#endif /* AMR_CAN_BUS_H */
