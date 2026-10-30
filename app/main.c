/**
 * @file    main.c
 * @brief   固件入口。
 *
 * 范围随里程碑扩展（阶段定义与进度见 DEVELOPMENT_GUIDE.md 13 章）：
 *   已具备：时钟 + 串口 + FreeRTOS + 以太网（LwIP 静态 IP）+ 独立看门狗
 *           + 按任务表创建全部任务 + 栈水位监控 + CAN1（电机总线）
 *   尚未填入：各任务的**业务内容** —— 逐项清单见 app/tasks.c 的 task_tick()
 *
 * 设计约束（见 DEVELOPMENT_GUIDE.md 5.5）：
 *   本文件必须保持**极薄** —— 只做初始化、启动调度器，不放任何业务逻辑。
 */

#include "FreeRTOS.h"
#include "task.h"

#include "stm32f4xx_hal.h"

#include <stdio.h>

#include "amr_types.h"
#include "bms_hold.h"
#include "can_bus.h"
#include "hal_timebase.h"
#include "log_service.h"
#include "net.h"
#include "safety_io.h"
#include "status_led.h"
#include "tasks.h"
#include "watchdog.h"
#if AMR_OTA_TCP_SERVER
#include "ota_tcp_board.h"
#endif
#include "watchdog_if.h"
#if AMR_OTA_APP
#include "ota_trial_board.h"
#endif

/* ------------------------------------------------------------------ */
/* 配置                                                                */
/* ------------------------------------------------------------------ */

/**
 * IWDG 超时。
 *
 * 取 2 s 而不是 1 s：看门狗现在**覆盖初始化全过程**，必须大于正常初始化
 * 的耗时（时钟 + 时基 + ETH/LwIP + 创建任务，实测约几百毫秒），
 * 否则会出现"启动即复位"的循环。
 *
 * 上限的约束来自运行时：汇总周期 10 ms，正常情况下每 10 ms 喂一次，
 * 2 s 有 200 倍余量。副作用是"真出问题时复位慢 2 s"，可接受。
 */
#define AMR_IWDG_TIMEOUT_MS     2000u

UART_HandleTypeDef huart4;   /* 调试串口，PC10=TX / PC11=RX */

/** 复位原因锁存值：main 最早期读走，等串口就绪后再打印。 */
static uint32_t s_reset_cause;

/* ------------------------------------------------------------------ */
/* 启动阶段标记（诊断用）                                              */
/*                                                                     */
/* ⚠️ 刻意放在 `.ccmram` 段：                                            */
/*   - .bss 在每次复位后会被启动代码清零，标记就没用了；                 */
/*   - .ccmram 在链接脚本里标了 (NOLOAD)，**不做上电初始化**，            */
/*     因此内容能跨复位保留 —— 这正是我们要的：复位后还能看到            */
/*     "上一次崩在哪一步"。                                             */
/*                                                                     */
/* 为什么需要它：当启动过程在几毫秒内就崩掉、且看门狗不断复位时，        */
/*   用调试器去读状态会被"观测动作本身"干扰（连接、halt 都会改变        */
/*   被观测的时间点）。让固件自己记录，才能拿到不受干扰的事实。          */
/*                                                                     */
/* 用法：复位若干次后 halt 一次，读 g_boot_trace 即可。                  */
/* ------------------------------------------------------------------ */

volatile struct {
    uint32_t boot_count;   /**< 累计启动次数，>1 说明在复位循环里        */
    uint32_t stage;        /**< 最后到达的阶段编号，见下面的 AMR_BOOT_* */
    uint32_t tick_at_stage;/**< 记录该阶段时的 uwTick                   */
} g_boot_trace __attribute__((section(".ccmram")));

/* 阶段编号：与下面 main() 里的 AMR_BOOT_MARK(n) 一一对应 */
enum {
    AMR_BOOT_START = 0,      /**< 进入 main                                  */
    AMR_BOOT_RESET_CAUSE,    /**< 复位原因已读取                            */
    AMR_BOOT_CLOCK,          /**< 系统时钟配置完成                          */
    AMR_BOOT_TIMEBASE,       /**< HAL 时基（TIM7）建立完成                  */
    AMR_BOOT_IWDG,           /**< 看门狗已启动                              */
    AMR_BOOT_GPIO,           /**< GPIO 时钟已开                             */
    AMR_BOOT_UART,           /**< 调试串口已初始化                          */
    AMR_BOOT_CAN,            /**< CAN1（电机总线）已初始化                  */
    AMR_BOOT_RUNTIME_STATS,  /**< DWT 运行时间统计已初始化                  */
    AMR_BOOT_NET,            /**< 网络（LwIP + ETH）初始化完成              */
    AMR_BOOT_TASKS,          /**< 10 个任务已创建                           */
    AMR_BOOT_SCHEDULER       /**< 即将启动调度器                            */
};

/** 记录"已到达某阶段"。写两次是为了让调试器即使在写入途中被打断也能读到有效值。 */
#define AMR_BOOT_MARK(n)                                    \
    do {                                                    \
        g_boot_trace.stage         = (uint32_t)(n);         \
        g_boot_trace.tick_at_stage = (uint32_t)HAL_GetTick();\
    } while (0)

/* ------------------------------------------------------------------ */
/* 前向声明                                                            */
/* ------------------------------------------------------------------ */

void Error_Handler(void);
static void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_UART4_Init(void);

/* ------------------------------------------------------------------ */
/* printf 重定向                                                       */
/*                                                                     */
/* config/FreeRTOSConfig.h 里 configUSE_NEWLIB_REENTRANT = 0，          */
/* 所以 _write 不是线程安全的。打印点约定见该文件的「打印约定」注释。    */
/* ------------------------------------------------------------------ */

int _write(int fd, char *ptr, int len)
{
    (void)fd;

    /* 首选网口：整行一个 UDP 报文，笔记本在另一头收就行，不受线长限制。
       返回 false 表示网络还没起来（上电早期 / 网线没插）——那种情况下
       才回退串口，保证开机阶段的日志一条都不丢。 */
    if (!amr_net_log_write(ptr, len)) {
        if (huart4.Instance != NULL) {
            (void)HAL_UART_Transmit(&huart4, (uint8_t *)ptr, (uint16_t)len, 100u);
        }
    }
    return len;
}

/* ------------------------------------------------------------------ */
/* 复位原因解码                                                        */
/*                                                                     */
/* IWDG 放最前判断：它是唯一需要立刻警惕的复位原因 —— 说明某个任务没能   */
/* 按时上报，系统曾经失去实时性。其它几个在正常上下电流程里都会出现。    */
/* ------------------------------------------------------------------ */

static const char *reset_cause_str(uint32_t c)
{
    if ((c & AMR_RESET_IWDG)     != 0u) { return "IWDG (watchdog)"; }
    if ((c & AMR_RESET_SOFTWARE) != 0u) { return "SOFTWARE"; }
    if ((c & AMR_RESET_PIN)      != 0u) { return "PIN (NRST)"; }
    if ((c & AMR_RESET_BOR)      != 0u) { return "BOR (brown-out)"; }
    if ((c & AMR_RESET_POR)      != 0u) { return "POR (power-on)"; }
    if ((c & AMR_RESET_LOWPOWER) != 0u) { return "LOWPOWER"; }
    return "UNKNOWN";
}

/* ------------------------------------------------------------------ */
/* 入口                                                                */
/* ------------------------------------------------------------------ */

int main(void)
{
    HAL_Init();

    g_boot_trace.boot_count++;          /* >1 说明处于复位循环中 */
    AMR_BOOT_MARK(AMR_BOOT_START);

    /* ------------------------------------------------------------------
     * ⚠️ 时基必须**最先**建立 —— 早于任何依赖 HAL 超时的调用。
     *
     * HAL 的超时机制贯穿整个库：HAL_Delay()、各外设 HAL_xxx_Init() 内部的
     * 等待循环、甚至 HAL_IWDG_Init() 自己，都用 HAL_GetTick() 判超时。
     *
     * 本实现基于 DWT 周期计数器，**既不依赖中断、也不依赖系统时钟已配置好**
     * （换算用当前的 SystemCoreClock），所以可以放在全流程最前面。
     *
     * 这里踩过两次坑（tick hook / TIM7 中断），完整记录见
     * platform/hal_timebase.c 顶部 —— 两次的教训是同一个：
     * 时基不该依赖"只在调度器启动后才成立"或"可被屏蔽"的东西。
     * ------------------------------------------------------------------ */
    amr_hal_timebase_init();
#if AMR_OTA_APP
    amr_ota_app_early_init();
#endif
    AMR_BOOT_MARK(AMR_BOOT_TIMEBASE);

    /* 事件日志：清空环形缓冲。放在时基之后（日志条目带时间戳），
       放在一切"可能记事件"的动作之前。 */
    amr_log_init();

    /* ------------------------------------------------------------------
     * 复位原因必须**最早**读取。
     *
     * RCC_CSR 的复位标志是"有则置位、写 1 清全部"：晚读会被后续复位覆盖，
     * 也会被正常的上下电流程污染。而打印要等串口就绪，所以这里先锁存。
     * ------------------------------------------------------------------ */
    s_reset_cause = amr_watchdog_reset_cause();

    /* 第一次启动记一条 —— 顺便把复位原因带进日志，这样"复位循环"
       在日志里是可见的，而不是只能靠调试器读 g_boot_trace。 */
    amr_log_write((amr_time_us_t)HAL_GetTick() * 1000u,
                  AMR_LOG_INFO, AMR_LOG_EV_BOOT, s_reset_cause, 0u);

    SystemClock_Config();

    /* ------------------------------------------------------------------
     * ⚠️ 安全 IO 尽早初始化，把 DO 钉在**关断**态。
     *
     * 复位后到这一刻之间这些引脚是高阻的。硬件上光耦需要约 1.2V 正向电压
     * 才能导通，而引脚高阻时没有电流通路，所以本身是安全的；但"尽早显式
     * 置为输出低"把这个安全从"依赖器件特性"变成"由我们保证"。
     *
     * 这里只配置输出并统一写低；下面确认BMS常闭回路的关闭输出保持态。
     * 2026-10-15 用户曾确认 KA1 吸合即允许充电、要求 GPIO 初始化后吸合；
     * 2026-10-16 用户要求改为上电默认**不吸合**（OUT07 不拉低）⇒ 不再上电置高。
     * ------------------------------------------------------------------ */
    if (amr_safety_io_init() != AMR_OK) {
        Error_Handler();
    }

    /* BMS保持继电器已改为COM-NC：初始化后确认OUT00关闭。
     * 正常运行及复位/OTA时，线圈失电、NC闭合，保持供电。
     * 此调用不等待网络或自检，也不重新初始化其他DO。
     */
    if (amr_bms_hold_engage() != AMR_OK) {
        /* 设置失败继续保留诊断；正常NC接线默认态仍为线圈关断。 */
        printf("[boot] bms hold engage FAILED\n");
    }

    /* KA1 充电允许：PE2 高 -> 光耦/Q9 导通 -> OUT07 拉低 -> 线圈吸合。
       现车 J1.19 接 +24V、J1.22 接 OUT07。
       ⚠️ 2026-10-16 用户要求改为**上电默认不拉低**：PE2 保持低电平，
       OUT07 不拉低、KA1 不得电，启动后**不默认**"允许充电"；充电允许
       改由运行期逻辑决定。amr_safety_io_init() 已统一写低，这里再显式
       写低一次，防止中途被改动。不代表 BMS 已开始充电。 */
    if (amr_safety_io_write(AMR_DO_OUT07, false) != AMR_OK) {
        Error_Handler();
    }

    /* ------------------------------------------------------------------
     * ⚠️ 看门狗尽早启动，覆盖**整个初始化过程**。
     *
     * 原先放在 main 的最后，本意是"把初始化排除在超时窗口之外，避免
     * 初始化稍慢就复位"。但那个取舍是错的：一旦初始化里出现死锁，
     * 看门狗还没开，板子就**无法自恢复**，只能重新烧录 —— 上面那个
     * HAL_Delay 死循环正是如此。
     *
     * 现在改为：初始化一开始就开狗，超时给到 2 s（远大于正常初始化耗时），
     * 于是任何启动期死锁都会在 2 s 后被复位，且复位原因会留下 IWDG 标志。
     *
     * 必须放在时基之后：HAL_IWDG_Init 内部用 HAL_GetTick 判超时。
     * ------------------------------------------------------------------ */
    if (amr_watchdog_hw_init(AMR_IWDG_TIMEOUT_MS) != AMR_OK) {
        Error_Handler();
    }
    amr_watchdog_hw_feed();

    MX_GPIO_Init();

    /* 状态灯尽早亮起来：BLUE 常亮 = "还在初始化"。
       跑起来之后由 DiagnosisTask 接管 —— 那时 BLUE 变心跳、RED 表故障。
       这样"上电之后灯怎么表现"本身就是一条启动进度信息：常亮还没起完，
       开始闪说明任务已经跑起来了。 */
    (void)amr_status_led_init();
    (void)amr_status_led_set(AMR_LED_BLUE, true);

    MX_UART4_Init();
    AMR_BOOT_MARK(AMR_BOOT_UART);

    /* ------------------------------------------------------------------
     * CAN1：电机总线（250 kbit/s，四台电机共用）。
     *
     * ⚠️ **失败不 Error_Handler，也不阻塞启动。**
     *    与网络同理：CAN 是通道，不是安全功能。上电早期吸合的 BMS 保持回路
     *    已经保住了供电，这里失败最差的结果是"电机不可用"，不该连带整车
     *    上不了电 —— 那正是 §J2.25/26 那个坑的教训（见 docs/pin-map.md 7.3）。
     *
     *    失败后诊断行会打出 can=0/0/0，而"有帧在动"只能从 rx 列看出来，
     *    所以那一行是唯一的观测点。
     *
     * 顺序说明：放在 UART 之后、网络之前。CAN 的初始化是纯寄存器操作
     *    （无阻塞等待），放哪都行；放在这里是因为它是**电机的唯一通路**，
     *    早一点起来，台架验证就能早一点看到帧。
     * ------------------------------------------------------------------ */
    if (amr_can_bus_init() != AMR_OK) {
        printf("[amr] can init FAILED, motors unavailable\r\n");
    }
    AMR_BOOT_MARK(AMR_BOOT_CAN);

    /* 运行时间统计的计数源（DWT），必须在调度器启动前初始化 */
    amr_runtime_stats_init();

    /* 网络：LwIP 内核线程 + 网卡 + 接收/链路任务。
       刻意让失败**不阻塞启动** —— 网络是通道，不是安全功能。
       这是初始化里最耗时的一步（HAL_ETH_Init + LwIP），故前后各喂一次狗。 */
    amr_watchdog_hw_feed();
    if (amr_net_start() != AMR_OK) {
        printf("[amr] net start FAILED, running without network\r\n");
    }
    amr_watchdog_hw_feed();
    AMR_BOOT_MARK(AMR_BOOT_NET);

    /* ------------------------------------------------------------------
     * 任务集合：按 interfaces/task_table.h 创建全部 10 个任务
     * （含 SupervisionTask、看门狗健康位初始化）。
     *
     * 放在最后的初始化位置是有意的：所有依赖（网络、时钟、串口）都就绪后
     * 才让受监督任务开始上报，避免它们在依赖未就绪时被看门狗判超期。
     * ------------------------------------------------------------------ */
    if (amr_tasks_start() != AMR_OK) {
        Error_Handler();
    }
#if AMR_OTA_TCP_SERVER
    if (!amr_ota_tcp_start()) { Error_Handler(); }
#endif
    amr_watchdog_hw_feed();
    AMR_BOOT_MARK(AMR_BOOT_TASKS);

    /* 开机横幅。此处调度器尚未启动、仍是单线程，因此不受打印约定的
       "单一输出点"约束（那条约束针对的是多任务并发）。 */
    printf("\r\n[amr] boot ok, sysclk = %lu Hz, reset = 0x%02lX %s\r\n",
           (unsigned long)SystemCoreClock,
           (unsigned long)s_reset_cause,
           reset_cause_str(s_reset_cause));

    /* 从这里开始，喂狗由 SupervisorTask 按健康位汇总结果决定 ——
       唯一的喂狗点，见 app/supervisor.c。 */
    vTaskStartScheduler();

    /* 调度器不应返回；返回即说明堆内存不足 */
    Error_Handler();
    return 0;
}

/* ------------------------------------------------------------------ */
/* 时钟：8 MHz HSE -> 168 MHz SYSCLK                                  */
/*                                                                     */
/* 参数与硬石工程一致（已从 YS-F4STD.ioc 的 RCC.* 字段核对过）：        */
/*   PLLM=8  -> VCO 输入 1 MHz                                        */
/*   PLLN=336-> VCO 输出 336 MHz                                      */
/*   PLLP=2  -> SYSCLK 168 MHz                                        */
/*   AHB=/1 -> 168 MHz, APB1=/4 -> 42 MHz, APB2=/2 -> 84 MHz          */
/*   Flash 等待周期 = 5（168 MHz @ VDD 2.7~3.6 V）                     */
/* ------------------------------------------------------------------ */

static void SystemClock_Config(void)
{
    RCC_OscInitTypeDef osc = {0};
    RCC_ClkInitTypeDef clk = {0};

    __HAL_RCC_PWR_CLK_ENABLE();
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

    osc.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
    osc.HSEState            = RCC_HSE_ON;
    osc.PLL.PLLState        = RCC_PLL_ON;
    osc.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM            = 8u;
    osc.PLL.PLLN            = 336u;
    osc.PLL.PLLP            = RCC_PLLP_DIV2;
    osc.PLL.PLLQ            = 7u;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    clk.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                       | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider  = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV4;
    clk.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_5) != HAL_OK) {
        Error_Handler();
    }
}

/* ------------------------------------------------------------------ */
/* GPIO：只开时钟，不驱动任何输出                                      */
/*                                                                     */
/* 不在这里猜引脚电平是有意的：还未核实各路 DI/DO 的实际接法，          */
/* 上电即驱动输出可能撞上安全相关回路。逐路确认后在 drivers/ 里做。     */
/* ------------------------------------------------------------------ */

static void MX_GPIO_Init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_GPIOH_CLK_ENABLE();
}

/* ------------------------------------------------------------------ */
/* 调试串口 UART4 @ 115200（引脚来自硬石工程，已核对）                  */
/* ------------------------------------------------------------------ */

static void MX_UART4_Init(void)
{
    huart4.Instance          = UART4;
    huart4.Init.BaudRate     = 115200u;
    huart4.Init.WordLength   = UART_WORDLENGTH_8B;
    huart4.Init.StopBits     = UART_STOPBITS_1;
    huart4.Init.Parity       = UART_PARITY_NONE;
    huart4.Init.Mode         = UART_MODE_TX_RX;
    huart4.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart4.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart4) != HAL_OK) {
        Error_Handler();
    }
}

/* ------------------------------------------------------------------ */
/* 错误处理                                                            */
/*                                                                     */
/* 不在这里复位：复位应当只有一个权威出口（IWDG）。                    */
/* 停住等看门狗动作，反而能留下"为什么停住"的现场。                    */
/* ------------------------------------------------------------------ */

void Error_Handler(void)
{
    __disable_irq();
    for (;;) {
    }
}
