/**
 * @file    tasks.c
 * @brief   按 interfaces/task_table.h 创建全部任务，并上报栈水位。
 *
 * ===========================================================================
 * 骨架阶段的定位
 * ===========================================================================
 *
 * 这一版建立的是**骨架**：任务的周期、优先级、栈、看门狗上报都已经是真的，
 * 但绝大多数任务的业务内容是空的（见 task_tick 里的 TODO 映射）。
 *
 * 这样做是有意的：把"节奏与资源"先固定下来，可以让一级看门狗和栈监控
 * **立刻开始工作**，而不是等业务写完再回头验证调度。骨架阶段就能发现
 * "某个任务栈开小了""优先级排布导致某任务被饿死"这类问题，
 * 比在业务塞满之后发现要便宜得多。
 *
 * ===========================================================================
 * 栈的静态分配：为什么用"池 + 切分"
 * ===========================================================================
 *
 * xTaskCreateStatic 要求栈大小是**编译期常量**，而任务表里的 stack_words
 * 是运行期读出来的。若为每个任务单独声明数组，就得把数字抄第二遍 ——
 * 那正是本表要消除的重复。
 *
 * 折中：开一块大小精确的池（AMR_TASK_STACK_TOTAL_WORDS），启动时按表的
 * 顺序切分。池的总量无法由编译器自动推导，因此由单测断言它与表一致
 * （tests/unit/test_task_table.c）。
 *
 * 切分只在启动时发生一次、永不释放，所以不存在碎片问题。
 */

#include "tasks.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>

#include "amr_types.h"
#include "bms_hold.h"
#include "log_service.h"
#include "net.h"
#include "shutdown.h"
#include "status_led.h"
#include "supervisor.h"
#include "task_table.h"
#include "watchdog_if.h"
#include "watchdog_service.h"

#include "ethernetif.h"

#include "can_bus.h"
#include "safety_channel.h"
#include "safety_io.h"
#include "safety_supervisor.h"

#include "log_service.h"

/* ------------------------------------------------------------------ */
/* 编译期核对                                                          */
/*                                                                     */
/* 优先级必须落在调度器允许的范围内。放一条最便宜的静态断言在这里，     */
/* 让"表里写了个 9"这类错误在编译期暴露，而不是等到运行期 configASSERT   */
/* 在某个任务创建时炸掉 —— 那时已经建了一半任务，现场更乱。             */
/* ------------------------------------------------------------------ */

#if (AMR_PRIO_MAX_USED >= configMAX_PRIORITIES)
#error "task_table.h 中的优先级超出 configMAX_PRIORITIES"
#endif

/* ------------------------------------------------------------------ */
/* 静态存储                                                            */
/* ------------------------------------------------------------------ */

/** 任务控制块：大小固定，可以开数组。 */
static StaticTask_t s_tcb[AMR_WD_COUNT];

/** 栈池：启动时按任务表顺序切分，只切一次、永不释放。 */
static StackType_t  s_stack_pool[AMR_TASK_STACK_TOTAL_WORDS];

/** 任务句柄，按表下标存放，供栈水位上报使用。 */
static TaskHandle_t s_handle[AMR_WD_COUNT];

/** 诊断输出的限流基准（只有 DiagnosisTask 会用到）。 */
static TickType_t   s_diag_last_print;

/** 状态灯心跳的翻转基准（只有 DiagnosisTask 会用到）。 */
static TickType_t   s_led_last_toggle;

/**
 * 已见到过 Heartbeat 的电机位图：bit(n-1) = node n。
 *
 * **只增不减**：它是"上电以来这台电机露过面吗"，不是"它现在在线吗"。
 * 在线判定需要超时窗口，而 node1/2（行走）**静止时完全沉默**
 * （`docs/can-protocol.md` §5），一刀切的超时会把它们误判成离线 ——
 * 那属于 `motor_device`（里程碑 M4），这里只回答"接线通不通"。
 */
static uint8_t      s_can_hb_mask;

/* ------------------------------------------------------------------ */
/* 时刻换算                                                            */
/*                                                                     */
/* 与 supervisor.c 同一约定：DWT 的 CYCCNT 只用于运行时间统计，          */
/* 看门狗与任务上报用内核 tick 换算即可（时限本就是毫秒量级）。          */
/* ------------------------------------------------------------------ */

static amr_time_us_t now_us(void)
{
    return (amr_time_us_t)((uint32_t)xTaskGetTickCount() * 1000u);
}

/* ------------------------------------------------------------------ */
/* CAN 总线的一拍                                                      */
/*                                                                     */
/* **台架验证用**：只做出队与计数，**不发任何报文、不解析**。           */
/* 目的很单一 —— 趁车架起来的时候一次性验掉物理层：接线、终端电阻、     */
/* 波特率、节点 ID。收到 Heartbeat 就说明这四样全对。                  */
/*                                                                     */
/* ⚠️ 这里**刻意不发帧**：一上来就发 PDO 等于在 NMT 状态未知、无人看护  */
/*    的情况下驱动电机，而本任务还没有能力管那个状态。                  */
/*    发送留给 `canopen_stack`（见下面的 `TODO(canopen)`）。            */
/* ------------------------------------------------------------------ */

/** 本车已知 COB-ID（依据 docs/can-protocol.md §2，均为实测反推）。 */
#define AMR_CAN_HB_BASE     0x700u   /**< +node ⇒ 0x701~0x704，约 1 Hz */
#define AMR_CAN_HB_NODE_MIN 1u
#define AMR_CAN_HB_NODE_MAX 4u
#define AMR_CAN_SYNC_ID     0x080u   /**< DLC 0，约 99 Hz */

/** 单拍最多出队的帧数，防止异常情况下把本拍拖长。 */
#define AMR_CAN_DRAIN_MAX   64u

static void canopen_tick(void)
{
    amr_can_frame_t f;
    unsigned        n;

    for (n = 0u; n < AMR_CAN_DRAIN_MAX; n++) {
        uint8_t node;

        if (!amr_can_bus_recv(&f)) {
            break;
        }

        /* SYNC 只说明"总线还活着、有人在发"，本身不携带信息，不计数。 */
        if ((f.id == AMR_CAN_SYNC_ID) && (f.dlc == 0u)) {
            continue;
        }

        /* Heartbeat：node = id - 0x700，bit(node-1) 置位。
           对 node1/2（行走）尤其重要 —— 它们静止时**完全沉默**，
           不靠心跳就无从知道驱动器还在不在（can-protocol.md §5）。 */
        node = (uint8_t)(f.id - AMR_CAN_HB_BASE);
        if ((f.id >= (AMR_CAN_HB_BASE + AMR_CAN_HB_NODE_MIN)) &&
            (f.id <= (AMR_CAN_HB_BASE + AMR_CAN_HB_NODE_MAX)) &&
            (f.dlc >= 1u)) {
            s_can_hb_mask |= (uint8_t)(1u << (node - 1u));
        }
    }
}

/* ------------------------------------------------------------------ */
/* 事件日志的一次性 dump                                               */
/*                                                                     */
/* log_service 一直在往环形缓冲里记事件（启动、看门狗不健康、任务超期、 */
/* 故障置位…），但此前**没有任何出口** —— amr_log_get() 只有单测在用。  */
/* 这里把它接到"唯一的常规输出点"上，日志就跟着诊断行一起走网口了。     */
/*                                                                     */
/* 为什么延迟 3 秒才打、且只打一次：                                   */
/*   · 上电头几秒各任务刚起、事件还没记全，立刻打会漏掉启动过程的记录；  */
/*   · 它是"上次运行留下了什么"的快照，反复打只会把实时诊断行挤掉。     */
/*                                                                     */
/* ⚠️ 不要把 dump 放到故障处理路径上：它会淹没那次故障本身，            */
/*    而且 dump 的耗时可能拖垮调用它的任务（supervisor.c 那条"打印把   */
/*    任务周期拖长"的教训同样适用）。                                   */
/* ------------------------------------------------------------------ */

/** 启动后延迟多少毫秒 dump 一次事件日志。 */
#define AMR_LOG_DUMP_DELAY_MS   3000u

/** 是否已 dump 过（只打一次）。 */
static bool s_log_dumped;

static void log_dump(void)
{
    amr_log_entry_t e;
    uint32_t i;

    printf("[log] count=%lu overwritten=%lu\n",
           (unsigned long)amr_log_count(),
           (unsigned long)amr_log_overwritten());

    if (amr_log_overwritten() != 0u) {
        /* 非零就意味着下面这些条目**不是完整的**，别当成全量。 */
        printf("[log] !! 日志不全：最旧的 %lu 条已被覆盖\n",
               (unsigned long)amr_log_overwritten());
    }

    /* idx=0 最新，往大走越来越旧 —— 所以打出来是**倒序**的（新的在前）。 */
    for (i = 0u; amr_log_get(i, &e); i++) {
        printf("[log] #%02lu t=%lums lv=%u ev=0x%04X a=%lu b=%lu\n",
               (unsigned long)i,
               (unsigned long)(e.stamp / 1000u),   /* µs -> ms */
               (unsigned)e.level,
               (unsigned)e.code,
               (unsigned long)e.a,
               (unsigned long)e.b);
    }
}

/* ------------------------------------------------------------------ */
/* DiagnosisTask 的调试输出                                            */
/*                                                                     */
/* 这是**唯一的常规输出点**（见 FreeRTOSConfig 的打印约定）。            */
/*                                                                     */
/* 限流用"距上次打印超过 1 s"判断，而不是 "tick % 1000 < period" 这种   */
/* 取模写法：后者依赖 tick 恰好落在周期的整数倍上，而 vTaskDelayUntil    */
/* 的相位由启动时刻决定，换个启动时序就会变成每周期都打印或不打印。      */
/* ------------------------------------------------------------------ */

static void diag_tick(void)
{
    const amr_eth_stats_t *eth = amr_ethernetif_stats();
    TickType_t now = xTaskGetTickCount();
    uint32_t   log_sent = 0u;
    uint32_t   log_failed = 0u;
    uint8_t    di_mask = 0u;
    uint8_t    act_mask = 0u;
    unsigned   i;

    /* ------------------------------------------------------------------
     * 状态灯（板载 D7 蓝 / D8 红，见 docs/pin-map.md 6.1）
     *
     *   BLUE = 心跳，500ms 翻转一次 ⇒ 正常时约 1Hz 闪烁
     *          它由 DiagnosisTask 驱动，所以"灯不闪了"就等于
     *          "诊断任务没在跑" —— 这正是运行指示要的语义。
     *   RED  = 故障，锁存：有任务历史不健康，或安全表决未允许运动
     *
     * 心跳放在 1 秒限流**之前**：限流是为了省串口/网络的流量，
     * 不该把心跳也拖慢。
     *
     * 用"距上次翻转超过 500ms"而不是 tick 取模 —— 理由同下面的限流注释：
     * 取模依赖 tick 恰好落在周期的整数倍上，而相位由启动时刻决定。
     * ------------------------------------------------------------------ */
    if ((now - s_led_last_toggle) >= pdMS_TO_TICKS(500)) {
        s_led_last_toggle = now;
        (void)amr_status_led_toggle(AMR_LED_BLUE);
    }
    (void)amr_status_led_set(AMR_LED_RED,
                             (watchdog_service_unhealthy_count() > 0u) ||
                             !amr_safety_motion_enabled());

    /* 开关机按钮的长按检测。
       ⚠️ 必须**每拍**调用、放在 1 秒限流之前 —— 漏看一次"松开"就会
       让长按计时断掉（见 app/shutdown.h）。它内部用时刻差判断，
       所以这里的调用周期抖动不影响结果。 */
    amr_shutdown_tick(amr_safety_channel_di(AMR_DI_IN12), (uint32_t)now);

    /* 事件日志：启动后满 3 秒 dump 一次，此后不再打。
       放在 1 秒限流之前 —— 它是一次性的，不该被限流吞掉。 */
    if (!s_log_dumped && (now >= pdMS_TO_TICKS(AMR_LOG_DUMP_DELAY_MS))) {
        s_log_dumped = true;
        log_dump();
    }

    if ((now - s_diag_last_print) < pdMS_TO_TICKS(1000)) {
        return;
    }
    s_diag_last_print = now;

    amr_net_log_stats(&log_sent, &log_failed);

    /* ------------------------------------------------------------------
     * 安全状态摘要 —— 上板逐路验证 DI 通路的观测点
     *
     *   di  = 8 路 DI 去抖后的**"有信号"标志**（不是引脚电平！1 = 有信号），
     *         位序即 amr_di_ch_t 的顺序：
     *         bit0=IN00 bit1=IN01 bit2=IN02 bit3=IN03
     *         bit4=IN10 bit5=IN11 bit6=IN12 bit7=IN13
     *   act = 交给表决的输入，位序即 amr_safety_src_t：
     *         0=ESTOP 1=前防撞 2=后防撞 3=举升上限 4=举升下限 5/6=旋转限位
     *   mv  = 1 表示"允许运动"（急停/防撞未锁存）
     *
     * 空闲且接线正常时应该是 **di=00**（低有效 + 上拉为高 ⇒ 全部"无信号"）、
     * act=00、mv=1。把某路 INxx 短接到 GND（或压下对应开关）后，
     * di 与 act 的对应位应置 1（实测确认值，别按"引脚电平"去读）。
     * ------------------------------------------------------------------ */
    for (i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
        if (amr_safety_channel_di((amr_di_ch_t)i)) {
            di_mask |= (uint8_t)(1u << i);
        }
    }
    {
        const bool *act = amr_safety_channel_active();

        for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
            if (act[i]) {
                act_mask |= (uint8_t)(1u << i);
            }
        }
    }

    /* ------------------------------------------------------------------
     * heap 两列的含义 —— 这是**验证 11.1「运行期不碰堆」的观测点**：
     *
     *   heap = 当前空闲 / 历史最小空闲
     *
     *   LwIP 初始化会从 heap_4 取走一块（tcpip 线程栈、邮箱、信号量），
     *   所以启动后第一行就会看到 heap 小于 8192 —— 这是预期的。
     *
     *   关键是**看它会不会继续变小**：
     *     · 两列长期不变  -> 运行期没有动态分配，11.1 成立
     *     · min 持续下降  -> 有代码在运行期申请内存，必须揪出来
     *
     *   heap_4 本身是静态数组（不是 libc malloc），所以总量在链接期就固定；
     *   这里要防的是"碎片化把静态预算慢慢吃光"。
     * ------------------------------------------------------------------ */
    /* ------------------------------------------------------------------
     * logs 两列的含义 —— 验证"日志走没走网口"：
     *
     *   logs = 已发出的行数 / **改走串口回退**的行数
     *
     *   回退**不等于丢失**：发送失败时本模块会返回 false，调用方整段改走
     *   串口，所以那一行仍然出来了 —— 只是不在网口上。
     *
     *   ⚠️ 典型回退窗口是**上电早期**：网卡已 up、ARP 还没解析出对端 MAC，
     *      LwIP 待发队列溢出。**调启动问题时要把串口接上**，
     *      否则会以为"开机阶段什么都没发生"。
     *
     *   网络未就绪时的回退**不计入**这里（预期行为，不是异常）。
     * ------------------------------------------------------------------ */
    /* ------------------------------------------------------------------
     * bms 一列的含义 —— **电池「远程开关」保持回路的吸合耗时（ms）**。
     *
     * 电池只给 **2 秒**窗口：窗口内没人把回路保持住就整车下电
     * （见 docs/bms-protocol-notes.md §0）。这一列就是拿来看余量的：
     *
     *   0（或几十 ms）：吸合在上电最早期 —— **正常且最好**的结果
     *   ⚠️ 逼近 2000：启动慢到危险，随时可能整车上不了电，必须查启动路径
     *   **4294967295（UINT32_MAX）：根本没吸合** —— 多半是继电器/接线问题、
     *      代码路径没走到，或者正在跑旧固件（见 app/bms_hold.h）
     *
     * hold 一列：开关机按钮**当前已按住多少 ms**。按住时会一路涨到 3000，
     *             到 3000 就执行关机（整车下电、日志随即中断）。
     *             ⚠️ 看到它涨到接近 3000，说明有人正在关机，不是故障。
     * ------------------------------------------------------------------ */
    /* ------------------------------------------------------------------
     * can 几列的含义 —— 验证「CAN 物理层通不通」：
     *
     *   can = rx/tx/drop   （已入队的帧 / 已发出的帧 / 因缓冲满丢弃的帧）
     *   bo  = bus-off 累计次数
     *   hb  = 已见过 Heartbeat 的电机位图（依据 docs/can-protocol.md §2）：
     *           bit0 = node1 行走   bit1 = node2 行走
     *           bit2 = node3 举升   bit3 = node4 托盘旋转
     *
     * **只有 hb=F（1111）才是四台全通**；缺哪一位就查那一台的接线与 Node ID。
     *
     * hb 只增不减：它回答的是"这台电机露过面吗"，不是"它现在在线吗"。
     * node1/2（行走）静止时**完全沉默**，在线判定需要超时窗口 —— 那属于
     * `motor_device`（M4），见 can-protocol.md §5。
     *
     * ⚠️ **rx 恒为 0 而上电正常时，先查接线与终端电阻，再怀疑波特率** ——
     *    波特率错的表现是"总线完全静默，连错误帧都没有"（见 interfaces/can_bus.h）。
     * ------------------------------------------------------------------ */
    {
        amr_can_stats_t cs;

        amr_can_bus_get_stats(&cs);

        printf("[amr] rx=%lu dmaerr=%lu tx=%lu | wd_bad=%lu | logs=%lu/%lu"
               " | di=%02X act=%02X mv=%u bms=%lu hold=%lu"
               " | can=%lu/%lu/%lu bo=%lu hb=%X"
               " | heap=%u/%u | %s\r\n",
               (unsigned long)eth->rx_frames,
               (unsigned long)eth->dma_errors,
               (unsigned long)eth->tx_frames,
               (unsigned long)watchdog_service_unhealthy_count(),
               (unsigned long)log_sent,
               (unsigned long)log_failed,
               (unsigned)di_mask,
               (unsigned)act_mask,
               (unsigned)(amr_safety_motion_enabled() ? 1u : 0u),
               (unsigned long)amr_bms_hold_delay_ms(),
               (unsigned long)amr_shutdown_held_ms(),
               (unsigned long)cs.rx_frames,
               (unsigned long)cs.tx_frames,
               (unsigned long)cs.rx_dropped,
               (unsigned long)cs.busoff,
               (unsigned)s_can_hb_mask,
               (unsigned)xPortGetFreeHeapSize(),
               (unsigned)xPortGetMinimumEverFreeHeapSize(),
               amr_tasks_stack_report());
    }
}

/* ------------------------------------------------------------------ */
/* 安全脊柱的一拍                                                      */
/*                                                                     */
/* 顺序即安全要求：读电平 → 归一化+消抖 → 表决，**在本周期内立刻生效**， */
/* 不经任何队列、事件或快照。这是指南 5.1 要点 3 说的"安全脊柱不依赖     */
/* 软件栈"—— 它不读命令快照、不等别的任务，因此 L1~L6 卡死也照样成立。  */
/*                                                                     */
/* 放在 SafetyTask（1ms，最高优先级）里跑；消抖参数按 1ms 采样周期标定，  */
/* 见 safety_channel.h 的 AMR_DI_NEED_SAMPLES。                         */
/* ------------------------------------------------------------------ */

static void safety_tick(void)
{
    uint8_t raw = 0u;

    if (amr_safety_io_read(&raw) != AMR_OK) {
        /* 读 GPIO 失败（理论上不该发生）时按"最不安全"处理：喂**全 1**。
           ⚠️ 2026-09-30 修正：此处原为全 0，理由"8 路 DI 全部低有效"。该前提已不成立 ——
              急停与开关机是**常闭**回路（高有效），喂全 0 意味着"回路闭合 = 未急停"，
              正好把急停放行了，是**失效危险**方向。
              喂全 1 则：常开类（限位/防撞条）判"有信号"，常闭类（急停）也判"有信号"
              ⇒ **两类都进失效安全侧**，宁可挡住不让动。
           这条由 test_safety_channel.c 的极性断言配套保护。 */
        raw = 0xFFu;
    }

    (void)amr_safety_channel_step(raw);

    /* 表决输入直接取通道模块的输出，中间不做任何加工 —— 加工点越多，
       安全逻辑越难核对。 */
    (void)amr_safety_update(amr_safety_channel_active());

    /* ---- 只记"变化"，不记"状态" ----
       安全状态是持续量，每毫秒记一次会把环形缓冲冲垮，真正关键的那条
       （第一次触发）反而被挤掉。所以只在**故障位发生增删**时记一条。

       记录本身不是为了实时反应（那是表决的职责），而是为了**事后说清
       什么时候触发了什么** —— 二级/三级监督的输入。 */
    {
        static fault_bitmap_t s_prev_faults;
        const fault_bitmap_t  now_faults = amr_safety_faults();
        const fault_bitmap_t  appeared   = now_faults & ~s_prev_faults;
        const fault_bitmap_t  vanished   = s_prev_faults & ~now_faults;

        if (appeared != FAULT_BIT_NONE) {
            amr_log_write(now_us(), AMR_LOG_ERROR, AMR_LOG_EV_SAFETY_TRIP,
                          (uint32_t)appeared, (uint32_t)now_faults);
        }
        if (vanished != FAULT_BIT_NONE) {
            amr_log_write(now_us(), AMR_LOG_WARN, AMR_LOG_EV_SAFETY_CLEAR,
                          (uint32_t)vanished, 0u);
        }
        s_prev_faults = now_faults;
    }
}

/* ------------------------------------------------------------------ */
/* 各任务的周期工作                                                    */
/*                                                                     */
/* 骨架阶段绝大多数是空的。这里刻意把"将来要填什么"列出来，             */
/* 让后续工作有明确落点，也避免后来者以为这些空函数是遗留垃圾。         */
/*                                                                     */
/* ⚠️ 写 TODO 时**写"缺什么、为什么"，别写"哪个阶段做"** —— 阶段号会随  */
/*    计划变动而腐烂，本文件就有过先例（见 463 行的更正记录）。          */
/* ------------------------------------------------------------------ */

static void task_tick(const amr_task_desc_t *d)
{
    switch (d->id) {
        case AMR_WD_DIAG:
            diag_tick();
            /* TODO(storage): **掉电保护** —— log_service 的环形缓冲与事件记录
               已完成（services/log/），剩"落盘"这一段，要等 storage_service
               （EEPROM + W25Q128）。
               2026-09-30 更正：此处原为「TODO(P5): 环形缓冲、事件记录、掉电保护」，
               前两项其实早就做完了，标记却没销 —— 典型的"阶段号掩盖真实状态"。 */
            break;

        case AMR_WD_SAFETY:
            /* 安全脊柱：读 DI → 归一化+消抖 → 表决。见 safety_tick()。
               TODO(safety-do): 按表决结果驱动安全 DO（切断/使能）。
               ⚠️ **范围待重新界定**：原有措辞是"需先确定各 DO 通道的用途"，
                  但 2026-09-30 已确认**急停由电机驱动器自带功能硬切动力、
                  不经 MCU**（见 docs/pin-map.md 7.7）。于是"MCU 到底要不要
                  输出切断信号"这件事本身变小了 —— 重新划范围之前，
                  不要照旧把它当成一大块工作。 */
            safety_tick();
            break;

        case AMR_WD_CANOPEN:
            /* 目前只做出队与心跳计数（见 canopen_tick）。
               TODO(canopen): canopen_stack —— NMT / Heartbeat / EMCY / SDO / PDO
                              ⇒ 里程碑 M3（CANopen 与单电机） */
            canopen_tick();
            break;

        case AMR_WD_MOTION:
            /* TODO(motion): cmd_arbiter / chassis_control / odometry / motor_device
                            ⇒ 里程碑 M4（四电机及机构） */
            break;

        case AMR_WD_MECHANISM:
            /* TODO(mechanism): mechanism_control / mechanism_flow（举升、旋转、回零）
                               ⇒ 里程碑 M4 */
            break;

        case AMR_WD_DEVICE:
            /* TODO(bms/charge): bms_device（485 轮询）/ charge_flow
                                ⇒ 里程碑 M5（安全和辅助设备） */
            break;

        case AMR_WD_DMX:
            /* TODO(dmx): dmx_device（灯带 DMX512 输出）⇒ 里程碑 M5 */
            break;

        default:
            /* SupervisorTask 有独立的任务体（见 supervisor.c）；
               MicroRos / Storage 是事件驱动，不走这里。 */
            break;
    }
}

/* ------------------------------------------------------------------ */
/* 任务体                                                              */
/* ------------------------------------------------------------------ */

/**
 * @brief 通用周期任务体 —— 由任务表驱动，不必为每个任务写一份。
 *
 * 顺序很重要：**先上报健康位，再做本周期的工作**。
 * 反过来会让"本周期工作耗时过长"表现为"下一个周期才超期"，
 * 把故障时间点向后偏移一个周期，日志与现场就对不上了。
 */
static void periodic_task_body(void *argument)
{
    const amr_task_desc_t *d = (const amr_task_desc_t *)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        (void)watchdog_service_alive(d->id, now_us());

        task_tick(d);

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(d->period_ms));
    }
}

/**
 * @brief 事件驱动任务体。
 *
 * 事件驱动任务**不参与一级看门狗**（见 task_table.h）：
 * 它们的静默是正常状态，纳入健康位汇总等于保证误复位。
 *
 * 骨架阶段没有事件源，先永久阻塞在任务通知上 —— 用阻塞而不是空转，
 * 否则一个最低优先级的任务会持续吃掉空闲时间，掩盖真实的 CPU 占用率。
 */
static void event_task_body(void *argument)
{
    (void)argument;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        /* 事件驱动任务各要接什么 —— 两个模块**不在同一个里程碑**：
              MicroRosTask -> app_bridge / xrce_transport
                              ⇒ 对应 **M2「主链路」**（micro-ROS over UDP）
              StorageTask  -> storage_service / param_manager
                              ⇒ 对应 **M5/M6**（落盘与参数持久化）
           2026-09-30 补注：这两条原先挤在一句 `TODO(P6)` 里，导致 M2 在代码中
           完全不可见 —— 排查"micro-ROS 为什么还没做"时，从代码里看不出它属于
           哪一步。里程碑对应关系必须显式写出来，不能靠阶段号隐式携带。 */
    }
}

/* ------------------------------------------------------------------ */
/* 创建                                                                */
/* ------------------------------------------------------------------ */

amr_rc_t amr_tasks_start(void)
{
    const amr_task_desc_t *tbl;
    StackType_t *next;
    size_t count;
    size_t i;

    tbl = amr_task_table(&count);

    if (count != (size_t)AMR_WD_COUNT) {
        /* 任务表与看门狗枚举数量不符：说明两边脱节了。
           与其带着错位跑起来，不如在启动阶段明确失败。 */
        return AMR_ERR_PARAM;
    }

    /* 健康位表必须先于任务创建而清空：任务一旦跑起来就会上报。 */
    watchdog_service_init();

    /* 安全状态同样要在任务跑起来之前就绪。
       注意 amr_safety_init() 之后 amr_safety_motion_enabled() 返回 **false**
       （"尚未收到任何表决输入"），直到 SafetyTask 跑完第一拍 —— 这正是
       要的上电行为：没读到输入之前不许动。 */
    amr_safety_init();
    amr_safety_channel_init();

    next = s_stack_pool;

    for (i = 0u; i < count; i++) {
        const amr_task_desc_t *d = &tbl[i];
        TaskFunction_t body;
        StackType_t   *stack;
        TaskHandle_t   handle;

        if (d->priority >= (uint32_t)configMAX_PRIORITIES) {
            return AMR_ERR_PARAM;
        }
        if (d->stack_words == 0u) {
            return AMR_ERR_PARAM;
        }

        /* 8 字节对齐：Cortex-M4 的 AAPCS 要求栈指针 8 字节对齐。
           StackType_t 是 4 字节，所以对齐到 2 个字的边界。 */
        if (((next - s_stack_pool) & 1u) != 0u) {
            next++;
        }
        stack = next;
        next += d->stack_words;

        if (next > (s_stack_pool + AMR_TASK_STACK_TOTAL_WORDS)) {
            /* 池不够 —— 意味着 AMR_TASK_STACK_TOTAL_WORDS 与表不一致。
               单测本应拦住这种情况，这里作为最后一道防线。 */
            return AMR_ERR_RANGE;
        }

        if (d->id == AMR_WD_SUPERVISOR) {
            body = amr_supervisor_task;
        } else if (d->period_ms == 0u) {
            body = event_task_body;
        } else {
            body = periodic_task_body;
        }

        handle = xTaskCreateStatic(body,
                                   d->name,
                                   d->stack_words,
                                   (void *)d,
                                   d->priority,
                                   stack,
                                   &s_tcb[i]);
        if (handle == NULL) {
            return AMR_ERR_IO;
        }

        s_handle[i] = handle;
    }

    return AMR_OK;
}

/* ------------------------------------------------------------------ */
/* 栈高水位（二级监督）                                                */
/*                                                                     */
/* configCHECK_FOR_STACK_OVERFLOW 只在**溢出时**报警，而溢出已经是事故。 */
/* 高水位给出的是趋势：剩余量持续下降说明该任务栈开小了，               */
/* 能在溢出之前发现。                                                  */
/* ------------------------------------------------------------------ */

const char *amr_tasks_stack_report(void)
{
    static char buf[256];
    const amr_task_desc_t *tbl;
    size_t count;
    size_t i;
    int    used = 0;

    tbl = amr_task_table(&count);
    buf[0] = '\0';

    for (i = 0u; (i < count) && (i < (size_t)AMR_WD_COUNT); i++) {
        const amr_task_desc_t *d = &tbl[i];
        UBaseType_t left;
        int n;

        if (s_handle[i] == NULL) {
            continue;
        }

        /* uxTaskGetStackHighWaterMark 返回的是**历史最小剩余量**（单位字）。
           它比"当前剩余"更有价值：能抓住曾经出现过的瞬时深度。 */
        left = uxTaskGetStackHighWaterMark(s_handle[i]);

        n = snprintf(&buf[used], sizeof(buf) - (size_t)used,
                     "%s=%u/%u ", d->name, (unsigned)left,
                     (unsigned)d->stack_words);
        if (n <= 0) {
            break;
        }
        used += n;
        if ((size_t)used >= sizeof(buf)) {
            break;
        }
    }

    return buf;
}
