/**
 * @file    status_led.c
 * @brief   L2 板载 LED 的 GPIO 实现（**只在目标端编译**）。
 *
 * 契约见 interfaces/status_led.h，引脚依据见 docs/pin-map.md 第 6 节。
 *
 * ===========================================================================
 * PA0 / PA3 同时接到 PUL 脉冲输出端 —— 已实测无影响
 * ===========================================================================
 *
 * 硬石手册 2.14.1 原文：「需要说明的是 PA0 与 PA3 引脚与 PUL 输出端
 * 共用引脚，在编写程序时需要注意这个问题。」
 *
 * 上板实测结论：**D7 蓝灯亮度正常** ⇒ PUL 驱动级没有分走 LED 电流；
 * 且本板电机走 CANopen，**PUL 端子没接线** ⇒ 点灯时端子即使有信号也
 * 没有下游。**⇒ 保持现状，本文件不需要为此做任何处理。**
 *
 * ⚠️ **LED 是 PCB 走线焊在 PA0/PA3 上的，不是跳线** ⇒ 将来若真要启用
 *    脉冲输出，冲突**只能靠硬件解决**（把 LED 挪到别的空脚）。
 *    改下面这张引脚表**不会生效，只会让灯不亮**。
 */
#include "status_led.h"

#include "stm32f4xx_hal.h"

/* ------------------------------------------------------------------ */
/* 引脚表                                                              */
/*                                                                     */
/* ⚠️ 必须与 docs/pin-map.md 第 6 节一致。改引脚只改这里和文档。         */
/* 正逻辑：高电平点亮（LED 阳极经 1K 接引脚，阴极接 GND）。             */
/* ------------------------------------------------------------------ */

static const struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
} s_led_pin[AMR_LED_COUNT] = {
    { GPIOA, GPIO_PIN_0 },   /* AMR_LED_BLUE —— D7 */
    { GPIOA, GPIO_PIN_3 },   /* AMR_LED_RED  —— D8 */
};

amr_rc_t amr_status_led_init(void)
{
    GPIO_InitTypeDef g = {0};
    unsigned i;

    /* GPIOA 已由以太网 MSP 使能过；重复使能是幂等的，且不依赖初始化
       顺序（与 safety_io 同样的理由）。 */
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* ---- 先写电平，再配输出 ----
       配置成输出的一瞬间引脚就开始驱动 ODR 里的值。这里显式先写低，
       保证"上电即灭"，不会因复位值以外的原因闪一下。 */
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_0 | GPIO_PIN_3, GPIO_PIN_RESET);

    g.Mode  = GPIO_MODE_OUTPUT_PP;
    g.Pull  = GPIO_NOPULL;
    /* 只是状态灯，用最低翻转速率档，少往 PUL 那边灌高频边沿。 */
    g.Speed = GPIO_SPEED_FREQ_LOW;

    for (i = 0u; i < (unsigned)AMR_LED_COUNT; i++) {
        g.Pin = s_led_pin[i].pin;
        HAL_GPIO_Init(s_led_pin[i].port, &g);
    }

    return AMR_OK;
}

amr_rc_t amr_status_led_set(amr_led_t led, bool on)
{
    if ((unsigned)led >= (unsigned)AMR_LED_COUNT) {
        return AMR_ERR_PARAM;
    }

    HAL_GPIO_WritePin(s_led_pin[led].port, s_led_pin[led].pin,
                      on ? GPIO_PIN_SET : GPIO_PIN_RESET);

    return AMR_OK;
}

amr_rc_t amr_status_led_toggle(amr_led_t led)
{
    if ((unsigned)led >= (unsigned)AMR_LED_COUNT) {
        return AMR_ERR_PARAM;
    }

    HAL_GPIO_TogglePin(s_led_pin[led].port, s_led_pin[led].pin);

    return AMR_OK;
}
