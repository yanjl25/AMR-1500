/**
 * @file    stm32f4xx_hal_msp.c
 * @brief   HAL 的 MCU 支持包 —— 外设底层初始化（时钟使能、引脚、NVIC）。
 *
 * 职责边界：这里只做「把引脚和时钟接上」，不做任何业务判断。
 * 业务语义一律留在 drivers/ 与 services/ 层。
 */

#include "stm32f4xx_hal.h"

/* ------------------------------------------------------------------ */
/* 全局 MSP                                                            */
/* ------------------------------------------------------------------ */

void HAL_MspInit(void)
{
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    __HAL_RCC_PWR_CLK_ENABLE();

    /* 中断优先级分组：4 位全部给抢占优先级。
       必须与 FreeRTOS 的 configPRIO_BITS = 4 保持一致，
       否则 configMAX_SYSCALL_INTERRUPT_PRIORITY 会算错。 */
    HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);
}

/* ------------------------------------------------------------------ */
/* UART4 —— 调试串口                                                   */
/* 引脚：PC10 = TX, PC11 = RX（与硬石工程一致，已核对）                */
/* ------------------------------------------------------------------ */

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
    GPIO_InitTypeDef gpio = {0};

    if (huart->Instance != UART4) {
        return;
    }

    __HAL_RCC_UART4_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();

    gpio.Pin       = GPIO_PIN_10 | GPIO_PIN_11;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_PULLUP;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOC, &gpio);

    /* 调试串口用轮询发送，不开中断 —— 避免引入中断优先级问题。
       若改用 DMA，注意缓冲区必须落在 SRAM 区而非 CCM（见链接脚本）。     */
}

void HAL_UART_MspDeInit(UART_HandleTypeDef *huart)
{
    if (huart->Instance != UART4) {
        return;
    }

    __HAL_RCC_UART4_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_10 | GPIO_PIN_11);
}

/* ------------------------------------------------------------------ */
/* CAN1 —— 电机总线（板载收发器 TJA1042）                              */
/*                                                                     */
/* 引脚：PB8 = CAN1_RX（接 TJA1042 的 RO）、PB9 = CAN1_TX（接它的 DI）。 */
/* 依据：hardware-resource-requirements.md 附录 C.2「其他板载占用」。    */
/*                                                                     */
/* ⚠️ 这里是 **MCU 侧方向**，不是总线的 H/L。PB8/PB9 连的是收发器的     */
/*    TTL 侧，差分线在收发器另一头。docs/pin-map.md 把它们标成          */
/*    `CAN1_H`/`CAN1_L` 是沿用原厂线束的网络名，**不要据此把 MCU 引脚   */
/*    当差分线接**。                                                    */
/* ------------------------------------------------------------------ */

void HAL_CAN_MspInit(CAN_HandleTypeDef *hcan)
{
    GPIO_InitTypeDef gpio = {0};

    if (hcan->Instance != CAN1) {
        return;
    }

    __HAL_RCC_CAN1_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /* AF9 = CAN1（F4 上 CAN1 在 PB8/PB9 是 AF9；CAN2 才是 AF9 的另一组） */
    gpio.Pin       = GPIO_PIN_8 | GPIO_PIN_9;
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* 抢占优先级 5：与 ETH 同档。
       本驱动的 ISR **不调用 FreeRTOS API**，理论上可以更紧急；这里刻意与 ETH
       保持一致 —— 将来若要在 ISR 里发通知，这个优先级已经是对的，不用回来改
       （理由见 interfaces/can_bus.h）。数值越大优先级越低，是 Cortex-M 的
       反直觉之处。依据 ADR-0001 C4 与 GUIDE 9.6。 */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 5, 0);
    HAL_NVIC_SetPriority(CAN1_SCE_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_EnableIRQ(CAN1_SCE_IRQn);
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef *hcan)
{
    if (hcan->Instance != CAN1) {
        return;
    }

    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_SCE_IRQn);
    __HAL_RCC_CAN1_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_8 | GPIO_PIN_9);
}

/* ------------------------------------------------------------------ */
/* ETH —— RMII + LAN8720A                                              */
/*                                                                     */
/* 引脚（与硬石工程一致，已核对）：                                     */
/*     PB2  -> ETH_RST      (PHY 复位，普通输出)                        */
/*     PC1  -> ETH_MDC                                                  */
/*     PA1  -> ETH_REF_CLK   (50 MHz 由 PHY 提供)                       */
/*     PA2  -> ETH_MDIO                                                 */
/*     PA7  -> ETH_CRS_DV                                               */
/*     PC4  -> ETH_RXD0                                                 */
/*     PC5  -> ETH_RXD1                                                 */
/*     PG11 -> ETH_TX_EN                                                */
/*     PG13 -> ETH_TXD0                                                 */
/*     PG14 -> ETH_TXD1                                                 */
/* ------------------------------------------------------------------ */

void HAL_ETH_MspInit(ETH_HandleTypeDef *heth)
{
    GPIO_InitTypeDef gpio = {0};

    (void)heth;   /* 本板只有一路 ETH，引脚固定，不需要按句柄分支 */

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOG_CLK_ENABLE();

    __HAL_RCC_ETH_CLK_ENABLE();   /* ETHMAC + ETHMACTX + ETHMACRX */

    /* PHY 复位引脚：拉高释放复位。保持与硬石工程一致，
       若将来硬件改版需同步调整。 */
    HAL_GPIO_WritePin(GPIOB, GPIO_PIN_2, GPIO_PIN_SET);
    gpio.Pin   = GPIO_PIN_2;
    gpio.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio.Pull  = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* RMII 数据/控制引脚，全部 AF11 */
    gpio.Mode      = GPIO_MODE_AF_PP;
    gpio.Pull      = GPIO_NOPULL;
    gpio.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF11_ETH;

    gpio.Pin = GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5;          /* MDC/RXD0/RXD1 */
    HAL_GPIO_Init(GPIOC, &gpio);

    gpio.Pin = GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_7;          /* REF_CLK/MDIO/CRS_DV */
    HAL_GPIO_Init(GPIOA, &gpio);

    gpio.Pin = GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14;        /* TX_EN/TXD0/TXD1 */
    HAL_GPIO_Init(GPIOG, &gpio);

    /* ------------------------------------------------------------------
     * ⚠️ 中断优先级：**必须数值 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY**
     *
     *   本项目的 ETH 中断处理里调用了 xSemaphoreGiveFromISR()，因此它属于
     *   「可调用 FreeRTOS API 的中断」，抢占优先级数值必须不小于 5
     *   （见 config/FreeRTOSConfig.h）。
     *
     *   硬石工程把这里设成 1 —— 在裸机下没问题，但挂上 FreeRTOS 后
     *   优先级 1 高于 configMAX_SYSCALL_INTERRUPT_PRIORITY，会直接触发
     *   内核断言（configASSERT 打开时）或静默破坏临界区（关闭时）。
     *
     *   注意数值越大优先级越低，这是 Cortex-M 的反直觉之处。
     *   依据：ADR-0001 C4、DEVELOPMENT_GUIDE.md 9.6。
     * ------------------------------------------------------------------ */
    HAL_NVIC_SetPriority(ETH_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(ETH_IRQn);
}

void HAL_ETH_MspDeInit(ETH_HandleTypeDef *heth)
{
    (void)heth;

    HAL_NVIC_DisableIRQ(ETH_IRQn);
    __HAL_RCC_ETH_CLK_DISABLE();

    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_1 | GPIO_PIN_2 | GPIO_PIN_7);
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_2);
    HAL_GPIO_DeInit(GPIOC, GPIO_PIN_1 | GPIO_PIN_4 | GPIO_PIN_5);
    HAL_GPIO_DeInit(GPIOG, GPIO_PIN_11 | GPIO_PIN_13 | GPIO_PIN_14);
}
