/**
 * @file    dmx_link.c
 * @brief   L2 灯带物理层实现 —— USART3 + Break/MAB 波形。
 *
 * ⚠️ 本文件碰 HAL，**只在目标端编译**（不在 amr_core 里）。
 *    协议与时序的依据见 interfaces/dmx_link.h 顶部的说明。
 */
#include "dmx_link.h"

#include "stm32f4xx_hal.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* 硬件映射（pin-map.md 5 章 + 整机原理图 p12 + YS-F4STD 原理图）     */
/* ------------------------------------------------------------------ */

/** 驱动板 J1.15 = 灯带 485A = PB10 = USART3_TX（开发板原理图标 U3_TX）。 */
#define DMX_TX_PORT          GPIOB
#define DMX_TX_PIN           GPIO_PIN_10
#define DMX_TX_AF            GPIO_AF7_USART3

/** 驱动板 J1.17 = SP485 的 DE 方向控制（只发 ⇒ 常置发送态）。 */
#define DMX_DE_PORT          GPIOE
#define DMX_DE_PIN           GPIO_PIN_0

/**
 * DE 极性：**1 = 发送**。
 *
 * 依据：SP485 的 DE 与 /RE 并联时，DE=1 且 /RE=1 ⇒ 驱动器使能、接收器禁用
 * ⇒ 发送（见 YS-F4STD 原理图 U6 的 DE3 / RE2）。
 * ⚠️ 若实测不亮，第一件事就是把这里改成 0 再试 —— 接反了不会报错，
 *    现象只是"灯永远不亮"，很容易误判成时序问题。
 */
#define DMX_DE_ACTIVE_HIGH   1

/* ------------------------------------------------------------------ */
/* 时序常量                                                            */
/* ------------------------------------------------------------------ */

/** DMX512 标准 Break：92µs 低电平（docs/灯带 协议文档 §时序）。 */
#define DMX_BREAK_US         92u

/** DMX512 标准 Mark After Break：12µs 高电平。 */
#define DMX_MAB_US           12u

/** 250kbps 下 1 字节 = 11 bit × 4µs = 44µs（8N2）。 */
#define DMX_US_PER_BYTE      44u

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

static UART_HandleTypeDef s_uart;
static bool                s_inited;
static bool                s_busy;
static uint32_t            s_frames;
static uint32_t            s_errors;
static uint32_t            s_last_hal_error, s_last_error_ms;

/* ------------------------------------------------------------------ */
/* 内部                                                                */
/* ------------------------------------------------------------------ */

/** PB10 切成普通推挽输出（用于产生 Break / MAB）。 */
static void tx_as_gpio(void)
{
    GPIO_InitTypeDef g;

    (void)memset(&g, 0, sizeof(g));
    g.Pin   = DMX_TX_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;   /* 250kbps 边沿要快 */
    HAL_GPIO_Init(DMX_TX_PORT, &g);
}

/** PB10 切回 USART3 复用。 */
static void tx_as_usart(void)
{
    GPIO_InitTypeDef g;

    (void)memset(&g, 0, sizeof(g));
    g.Pin       = DMX_TX_PIN;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = DMX_TX_AF;
    HAL_GPIO_Init(DMX_TX_PORT, &g);
}

/**
 * 精确微秒延时 —— 用 DWT 周期计数器，不用 HAL_Delay（那是毫秒级）。
 *
 * 92µs @168MHz ≈ 15456 个周期。空循环里不用 volatile 变量，
 * 编译器不会优化掉对 DWT->CYCCNT 的读（它是内存映射寄存器），
 * 但加 `__NOP()` 更稳妥地防止"读两次被判成不变"这类优化。
 */
static void delay_us(uint32_t us)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t ticks_per_us = (uint32_t)(SystemCoreClock / 1000000u);
    const uint32_t start = DWT->CYCCNT;
    const uint32_t ticks = us * ticks_per_us;

    while ((uint32_t)(DWT->CYCCNT - start) < ticks) {
        /* 调试器可能在延时中途断开并清 DEMCR，恢复计数避免死循环。 */
        if ((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) == 0u) {
            CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        }
        __NOP();
    }
}

/**
 * DWT 周期计数器 —— 延时精度的前提，没开它 delay_us 会死循环。
 *
 * ⚠️ **刻意不写 `DWT->CYCCNT = 0`**（2026-10-10 首版写了，是个隐患）：
 *   工程里 `amr_hal_timebase_init()` 已经把 `HAL_GetTick()` 整个覆盖成
 *   DWT 周期差累计的毫秒数，也就是说 HAL 毫秒时基与运行统计共享这个
 *   寄存器。在任务运行期把它清零，会让并发的
 *   `HAL_UART_Transmit` 超时判断看到 `(HAL_GetTick() - tickstart)` 出现
 *   巨大下溢值 ⇒ 判定"已超时"立即返回 HAL_TIMEOUT。
 *   而 FreeRTOS 的运行时间统计（`configGENERATE_RUN_TIME_STATS`）也在读它。
 *   ⇒ 这里只做"幂等使能"，与 platform/hal_timebase.c 的做法保持一致。
 */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */

amr_rc_t amr_dmx_link_init(void)
{
    GPIO_InitTypeDef g;

    if (s_inited) {
        return AMR_OK;
    }

    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    dwt_init();

    /* DE：DMX 只发不收 ⇒ 常置发送态（见 dmx_link.h 的电气说明） */
    (void)memset(&g, 0, sizeof(g));
    g.Pin   = DMX_DE_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(DMX_DE_PORT, &g);
    HAL_GPIO_WritePin(DMX_DE_PORT, DMX_DE_PIN,
                      (DMX_DE_ACTIVE_HIGH != 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* TX 先当普通 IO 用（空闲 = 高 = Mark），不要一上电就发噪声 */
    tx_as_gpio();
    HAL_GPIO_WritePin(DMX_TX_PORT, DMX_TX_PIN, GPIO_PIN_SET);

    /* USART3：250kbps / 8N2 / 只发送
       ⚠️ 8N2 的第 2 个停止位是 DMX512 的硬要求（接收器采样余量），
          写成 8N1 的话字节时长变成 40µs，部分灯带会拒收。 */
    (void)memset(&s_uart, 0, sizeof(s_uart));
    s_uart.Instance          = USART3;
    s_uart.Init.BaudRate     = 250000u;
    s_uart.Init.WordLength   = UART_WORDLENGTH_8B;
    s_uart.Init.StopBits     = UART_STOPBITS_2;
    s_uart.Init.Parity       = UART_PARITY_NONE;
    s_uart.Init.Mode         = UART_MODE_TX;
    s_uart.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    s_uart.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&s_uart) != HAL_OK) {
        s_errors++;
        return AMR_ERR_IO;
    }

    s_inited = true;
    return AMR_OK;
}

amr_rc_t amr_dmx_link_send(const uint8_t *frame, unsigned len)
{
    uint32_t timeout_ms;
    uint32_t started;
    HAL_StatusTypeDef result;

    if (!s_inited) {
        return AMR_ERR_NOT_READY;
    }
    if ((frame == NULL) || (len < 2u) || (len > 513u)) {
        s_errors++;
        return AMR_ERR_PARAM;
    }
    if (s_busy) {
        return AMR_ERR_BUSY;
    }

    s_busy = true;

    /* ① 进发送态 */
    HAL_GPIO_WritePin(DMX_DE_PORT, DMX_DE_PIN,
                      (DMX_DE_ACTIVE_HIGH != 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    /* ② Break：92µs 低电平（PB10 此刻是 GPIO，不是 USART） */
    tx_as_gpio();
    HAL_GPIO_WritePin(DMX_TX_PORT, DMX_TX_PIN, GPIO_PIN_RESET);
    delay_us(DMX_BREAK_US);

    /* ③ MAB：12µs 高电平，让接收器电压恢复稳定 */
    HAL_GPIO_WritePin(DMX_TX_PORT, DMX_TX_PIN, GPIO_PIN_SET);
    delay_us(DMX_MAB_US);

    /* ④ 交回 USART 发数据（Start Code + 通道） */
    tx_as_usart();
    timeout_ms = ((uint32_t)len * DMX_US_PER_BYTE) / 1000u + 20u;
    started = HAL_GetTick();
    result = HAL_UART_Transmit(&s_uart, (uint8_t *)frame, (uint16_t)len, timeout_ms);
    if (result != HAL_OK) {
        s_last_hal_error = (uint32_t)result;
        s_last_error_ms = HAL_GetTick() - started;
        s_errors++;
        s_busy = false;
        return AMR_ERR_IO;
    }

    /* ⑤ 回到空闲（Mark = 高）。用 GPIO 而非留在 AF：
          USART 空闲也是高，但显式摆回 GPIO 能保证下一帧的 Break 起点确定。 */
    tx_as_gpio();
    HAL_GPIO_WritePin(DMX_TX_PORT, DMX_TX_PIN, GPIO_PIN_SET);

    s_frames++;
    s_busy = false;
    return AMR_OK;
}

uint32_t amr_dmx_link_frames(void)
{
    return s_frames;
}

uint32_t amr_dmx_link_errors(void)
{
    return s_errors;
}

bool amr_dmx_link_de_state(void)
{
    return HAL_GPIO_ReadPin(DMX_DE_PORT, DMX_DE_PIN) == GPIO_PIN_SET;
}

uint32_t amr_dmx_link_last_hal_error(void) { return s_last_hal_error; }
uint32_t amr_dmx_link_last_error_ms(void) { return s_last_error_ms; }
