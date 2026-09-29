/**
 * @file    tasks.c
 * @brief   按 interfaces/task_table.h 创建全部任务，并上报栈水位。
 *
 * ===========================================================================
 * P4 阶段的定位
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
#include "supervisor.h"
#include "task_table.h"
#include "watchdog_if.h"
#include "watchdog_service.h"

#include "ethernetif.h"

#include "safety_channel.h"
#include "safety_io.h"
#include "safety_supervisor.h"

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
    uint8_t    di_mask = 0u;
    uint8_t    act_mask = 0u;
    unsigned   i;

    if ((now - s_diag_last_print) < pdMS_TO_TICKS(1000)) {
        return;
    }
    s_diag_last_print = now;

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
    printf("[amr] rx=%lu dmaerr=%lu tx=%lu | wd_bad=%lu | di=%02X act=%02X mv=%u"
           " | heap=%u/%u | %s\r\n",
           (unsigned long)eth->rx_frames,
           (unsigned long)eth->dma_errors,
           (unsigned long)eth->tx_frames,
           (unsigned long)watchdog_service_unhealthy_count(),
           (unsigned)di_mask,
           (unsigned)act_mask,
           (unsigned)(amr_safety_motion_enabled() ? 1u : 0u),
           (unsigned)xPortGetFreeHeapSize(),
           (unsigned)xPortGetMinimumEverFreeHeapSize(),
           amr_tasks_stack_report());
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
        /* 读 GPIO 失败（理论上不该发生）时按"最不安全"处理：
           喂全 0。本工程 8 路 DI 全部**低有效**，所以全 0 等价于
           "全部有信号" —— 宁可挡住不让动，也不能因为一次读失败就放行。
           这条前提由 test_safety_channel.c 断言保护：将来某组改成 PNP
           （高有效）时那条测试会失败，提醒同时改这里。 */
        raw = 0u;
    }

    (void)amr_safety_channel_step(raw);

    /* 表决输入直接取通道模块的输出，中间不做任何加工 —— 加工点越多，
       安全逻辑越难核对。 */
    (void)amr_safety_update(amr_safety_channel_active());
}

/* ------------------------------------------------------------------ */
/* 各任务的周期工作                                                    */
/*                                                                     */
/* 骨架阶段绝大多数是空的。这里刻意把"将来要填什么"列出来，             */
/* 让 P5~P7 有明确落点，也避免后来者以为这些空函数是遗留垃圾。           */
/* ------------------------------------------------------------------ */

static void task_tick(const amr_task_desc_t *d)
{
    switch (d->id) {
        case AMR_WD_DIAG:
            diag_tick();
            /* TODO(P5): log_service 环形缓冲、事件记录、掉电保护 */
            break;

        case AMR_WD_SAFETY:
            /* 安全脊柱：读 DI → 归一化+消抖 → 表决。见 safety_tick()。
               TODO(P5 后半): 按表决结果驱动安全 DO（切断/使能），
               需先确定各 DO 通道的用途 —— 目前只有 OUT07（充电允许）。 */
            safety_tick();
            break;

        case AMR_WD_CANOPEN:
            /* TODO(P6): canopen_stack —— CO_process() 派发、PDO 收发 */
            break;

        case AMR_WD_MOTION:
            /* TODO(P6): cmd_arbiter / chassis_control / odometry / motor_device */
            break;

        case AMR_WD_MECHANISM:
            /* TODO(P7): mechanism_control / mechanism_flow（举升、旋转、回零） */
            break;

        case AMR_WD_DEVICE:
            /* TODO(P7): bms_device（485 轮询）/ charge_flow */
            break;

        case AMR_WD_DMX:
            /* TODO(P7): dmx_device（灯带 DMX512 输出） */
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
        /* TODO(P6): MicroRosTask -> app_bridge / xrce_transport
                     StorageTask  -> storage_service / param_manager        */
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
