/**
 * @file    main.c
 * @brief   固件入口。
 *
 * 范围随里程碑扩展：
 *   P2：时钟 + 串口 + FreeRTOS 心跳
 *   P3：+ 以太网（LwIP 静态 IP，可 ping）+ 链路监视
 *        + 独立看门狗（IWDG）与唯一喂狗点
 *
 * 设计约束（见 DEVELOPMENT_GUIDE.md 5.5）：
 *   本文件必须保持**极薄** —— 只做初始化、启动调度器，不放任何业务逻辑。
 */

#include "FreeRTOS.h"
#include "task.h"

#include "stm32f4xx_hal.h"

#include <stdio.h>

#include "amr_types.h"
#include "ethernetif.h"
#include "net.h"
#include "supervisor.h"
#include "watchdog.h"
#include "watchdog_if.h"
#include "watchdog_service.h"

/* ------------------------------------------------------------------ */
/* 配置                                                                */
/* ------------------------------------------------------------------ */

/** IWDG 超时。取 1 s：远大于 10 ms 的汇总周期，也大于一次串口日志的耗时。 */
#define AMR_IWDG_TIMEOUT_MS     1000u

UART_HandleTypeDef huart4;   /* 调试串口，PC10=TX / PC11=RX */

/** 复位原因锁存值：main 最早期读走，等串口就绪后再打印。 */
static uint32_t s_reset_cause;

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
/* 所以 _write 不是线程安全的。约定：调试打印只允许从单一任务输出，    */
/* 当前就是下面的心跳任务（看门狗告警是极低频且限流过的，例外）。       */
/* ------------------------------------------------------------------ */

int _write(int fd, char *ptr, int len)
{
    (void)fd;
    if (huart4.Instance != NULL) {
        (void)HAL_UART_Transmit(&huart4, (uint8_t *)ptr, (uint16_t)len, 100u);
    }
    return len;
}

/* ------------------------------------------------------------------ */
/* 复位原因解码                                                        */
/*                                                                     */
/* IWDG 放在最前判断：它是唯一需要立刻引起警惕的复位原因 ——             */
/* 说明某个任务没能按时上报，系统曾经失去实时性。其它几个在正常        */
/* 上下电流程里都会出现，属于预期。                                    */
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
/* 心跳与诊断任务                                                      */
/* ------------------------------------------------------------------ */

static void HeartbeatTask(void *argument)
{
    TickType_t last_wake;
    (void)argument;

    printf("\r\n[amr] boot ok, sysclk = %lu Hz, reset = 0x%02lX %s\r\n",
           (unsigned long)SystemCoreClock,
           (unsigned long)s_reset_cause,
           reset_cause_str(s_reset_cause));

    last_wake = xTaskGetTickCount();

    for (;;) {
        const amr_eth_stats_t *eth = amr_ethernetif_stats();

        printf("[amr] hb rx=%lu rxbuf_fail=%lu rxpbf_fail=%lu "
               "tx=%lu txto=%lu dmaerr=%lu | wd_unhealthy=%lu heap=%u\r\n",
               (unsigned long)eth->rx_frames,
               (unsigned long)eth->rx_alloc_fail,
               (unsigned long)eth->rx_pbuf_fail,
               (unsigned long)eth->tx_frames,
               (unsigned long)eth->tx_timeout,
               (unsigned long)eth->dma_errors,
               (unsigned long)watchdog_service_unhealthy_count(),
               (unsigned)xPortGetFreeHeapSize());

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000));
    }
}

/* ------------------------------------------------------------------ */
/* 入口                                                                */
/* ------------------------------------------------------------------ */

int main(void)
{
    static StaticTask_t hb_tcb;
    static StackType_t  hb_stack[512];   /* 512 字 = 2 KB */

    HAL_Init();

    /* ------------------------------------------------------------------
     * 复位原因必须**最早**读取。
     *
     * RCC_CSR 的复位标志是"有则置位、写 1 清全部"：晚读会被后续复位覆盖，
     * 也会被正常的上下电流程污染。而打印要等串口就绪，所以这里先锁存，
     * 到心跳任务里再输出。
     * ------------------------------------------------------------------ */
    s_reset_cause = amr_watchdog_reset_cause();

    SystemClock_Config();

    MX_GPIO_Init();
    MX_UART4_Init();

    /* 运行时间统计的计数源（DWT），必须在调度器启动前初始化 */
    amr_runtime_stats_init();

    /* 网络：LwIP 内核线程 + 网卡 + 接收/链路任务。
       刻意让失败**不阻塞启动** —— 网络是通道，不是安全功能。 */
    if (amr_net_start() != AMR_OK) {
        printf("[amr] net start FAILED, running without network\r\n");
    }

    /* 监督任务：承载 watchdog_service，是全系统唯一喂狗点。
       必须在受监督任务之后创建，缩短"启动到首次喂狗"的窗口。 */
    if (amr_supervisor_start() != AMR_OK) {
        Error_Handler();
    }

    if (xTaskCreateStatic(HeartbeatTask,
                          "heartbeat",
                          512u,
                          NULL,
                          tskIDLE_PRIORITY + 1u,
                          hb_stack,
                          &hb_tcb) == NULL) {
        Error_Handler();
    }

    /* ------------------------------------------------------------------
     * ⚠️ 启动 IWDG —— 必须是 main 的最后一步。
     *
     * IWDG 由独立的 LSI 驱动，一旦启动**无法关闭**（复位后自动开始计数）。
     * 放在这里而不是更早，是为了把前面所有初始化过程排除在超时窗口之外，
     * 避免"初始化稍慢就复位"这种最难查的启动循环。
     *
     * 启动后从"没有人上报"到"所有任务首次上报"之间约几十毫秒，
     * 相对于 1 s 的时限有充足余量，因此不需要额外的启动宽限期。
     * ------------------------------------------------------------------ */
    if (amr_watchdog_hw_init(AMR_IWDG_TIMEOUT_MS) != AMR_OK) {
        Error_Handler();
    }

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
/* 不在这里猜引脚电平是有意的：P3 阶段还未核实各路 DI/DO 的实际接法，  */
/* 上电即驱动输出可能撞上安全相关回路。逐路确认后在 drivers/ 里做。    */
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
