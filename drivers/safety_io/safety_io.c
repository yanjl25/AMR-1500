/**
 * @file    safety_io.c
 * @brief   L2 安全 IO 的 GPIO 实现（**只在目标端编译**）。
 *
 * 契约见 interfaces/safety_io.h，引脚依据见 docs/pin-map.md。
 *
 * 本文件是整个安全链上**唯一**接触硬件寄存器的地方。它刻意做到最薄：
 * 只把引脚读成一个字节、把一个掩码写出去，不含任何判断逻辑 ——
 * 判断逻辑全在 services/safety/ 那三个纯 C 模块里，因为那些能在 PC 上单测，
 * 而这里不能。
 */
#include "safety_io.h"

#include "stm32f4xx_hal.h"

/* ------------------------------------------------------------------ */
/* 引脚表                                                              */
/*                                                                     */
/* ⚠️ 这两张表必须与 docs/pin-map.md 完全一致。改引脚只改这里和文档。    */
/* ------------------------------------------------------------------ */

/* ---- DI：PG0 ~ PG7，顺序即通道号 ---- */
static GPIO_TypeDef *const s_di_port = GPIOG;

static const uint16_t s_di_pin[AMR_DI_COUNT] = {
    GPIO_PIN_0,   /* AMR_DI_IN00 */
    GPIO_PIN_1,   /* AMR_DI_IN01 */
    GPIO_PIN_2,   /* AMR_DI_IN02 */
    GPIO_PIN_3,   /* AMR_DI_IN03 */
    GPIO_PIN_4,   /* AMR_DI_IN10 */
    GPIO_PIN_5,   /* AMR_DI_IN11 */
    GPIO_PIN_6,   /* AMR_DI_IN12 */
    GPIO_PIN_7,   /* AMR_DI_IN13 */
};

/* ---- DO：分散在 GPIOF / GPIOE ---- */
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} do_pin_t;

static const do_pin_t s_do_pin[AMR_DO_COUNT] = {
    { GPIOF, GPIO_PIN_8 },   /* AMR_DO_OUT00 */
    { GPIOF, GPIO_PIN_5 },   /* AMR_DO_OUT01 */
    { GPIOF, GPIO_PIN_4 },   /* AMR_DO_OUT02 */
    { GPIOF, GPIO_PIN_3 },   /* AMR_DO_OUT03 */
    { GPIOF, GPIO_PIN_2 },   /* AMR_DO_OUT04 */
    { GPIOE, GPIO_PIN_4 },   /* AMR_DO_OUT05 */
    { GPIOE, GPIO_PIN_3 },   /* AMR_DO_OUT06 */
    { GPIOE, GPIO_PIN_2 },   /* AMR_DO_OUT07 —— 充电允许继电器 */
};

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */

amr_rc_t amr_safety_io_init(void)
{
    GPIO_InitTypeDef g = {0};
    unsigned i;

    /* GPIOG 已由以太网 MSP 使能过，重复使能是幂等的（多个模块共用同一端口
       时各自使能一次，比依赖初始化顺序可靠）。 */
    __HAL_RCC_GPIOE_CLK_ENABLE();
    __HAL_RCC_GPIOF_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    /* ---- DO：**先写电平，再配输出** ----
       顺序不能反：配置成输出的一瞬间引脚就开始驱动 ODR 里的值，
       若此时 ODR 还是复位后的 0 倒是安全的，但显式先写一遍更稳 ——
       不依赖"复位值恰好是 0"这个隐含前提。 */
    for (i = 0u; i < (unsigned)AMR_DO_COUNT; i++) {
        (void)HAL_GPIO_WritePin(s_do_pin[i].port, s_do_pin[i].pin, GPIO_PIN_RESET);
    }
    for (i = 0u; i < (unsigned)AMR_DO_COUNT; i++) {
        g.Pin   = s_do_pin[i].pin;
        g.Mode  = GPIO_MODE_OUTPUT_PP;
        g.Pull  = GPIO_NOPULL;
        g.Speed = GPIO_SPEED_FREQ_LOW;   /* 驱动的是光耦，不需要快边沿 */
        HAL_GPIO_Init(s_do_pin[i].port, &g);
    }

    /* ---- DI：输入 + 上拉 ----
       板上已有 4.7K 上拉到 3V3（R45~R52），这里再使能内部上拉是**并联**，
       不冲突；好处是在板内 3V3 尚未建立时引脚也不会浮空。 */
    g.Pin   = GPIO_PIN_0 | GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_3 |
              GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
    g.Mode  = GPIO_MODE_INPUT;
    g.Pull  = GPIO_PULLUP;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(s_di_port, &g);

    return AMR_OK;
}

/* ------------------------------------------------------------------ */
/* 读                                                                  */
/* ------------------------------------------------------------------ */

amr_rc_t amr_safety_io_read(uint8_t *raw_bits)
{
    uint8_t  v = 0u;
    unsigned i;

    if (raw_bits == NULL) {
        return AMR_ERR_PARAM;
    }

    for (i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
        if (HAL_GPIO_ReadPin(s_di_port, s_di_pin[i]) == GPIO_PIN_SET) {
            v |= (uint8_t)(1u << i);
        }
    }

    *raw_bits = v;
    return AMR_OK;
}

/* ------------------------------------------------------------------ */
/* 写                                                                  */
/* ------------------------------------------------------------------ */

amr_rc_t amr_safety_io_write(amr_do_ch_t ch, bool on)
{
    if ((unsigned)ch >= (unsigned)AMR_DO_COUNT) {
        return AMR_ERR_PARAM;
    }

    (void)HAL_GPIO_WritePin(s_do_pin[ch].port, s_do_pin[ch].pin,
                            on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    return AMR_OK;
}

amr_rc_t amr_safety_io_read_outputs(uint16_t *bits)
{
    unsigned i;
    uint16_t value = 0u;
    if (bits == NULL) { return AMR_ERR_PARAM; }
    for (i = 0u; i < (unsigned)AMR_DO_COUNT; ++i) {
        if ((s_do_pin[i].port->ODR & s_do_pin[i].pin) != 0u) {
            value |= (uint16_t)(1u << i);
        }
    }
    *bits = value;
    return AMR_OK;
}

amr_rc_t amr_safety_io_write_all(uint16_t mask)
{
    unsigned i;

    for (i = 0u; i < (unsigned)AMR_DO_COUNT; i++) {
        const bool on = ((mask >> i) & 1u) != 0u;

        (void)HAL_GPIO_WritePin(s_do_pin[i].port, s_do_pin[i].pin,
                                on ? GPIO_PIN_SET : GPIO_PIN_RESET);
    }
    return AMR_OK;
}
