/**
 * @file    ethernetif.h
 * @brief   以太网接口驱动（LwIP netif 层）对外接口。
 *
 * 架构位置：L0 平台层。上层（comm / services / app）只应通过 netif 与
 * 本文件提供的诊断接口与之交互，不得直接碰 ETH 寄存器或 HAL 句柄。
 */
#ifndef AMR_ETHERNETIF_H
#define AMR_ETHERNETIF_H

#include "lwip/netif.h"

#include "amr_types.h"

/* ------------------------------------------------------------------ */
/* 诊断计数                                                            */
/*                                                                     */
/* 丢包到底丢在哪一环（DMA 环 / pbuf 池 / tcpip 邮箱），               */
/* 光看现象是分不出来的，必须有分项计数。见 5.7 的诊断要求。           */
/* ------------------------------------------------------------------ */

typedef struct {
    uint32_t rx_frames;         /**< 成功交给 LwIP 的帧数            */
    uint32_t rx_alloc_fail;     /**< DMA 侧缓冲池取不到缓冲的次数    */
    uint32_t rx_pbuf_fail;      /**< pbuf 分配失败（LwIP 池耗尽）    */
    uint32_t rx_link_errors;    /**< HAL ReadData非OK次数，包含无包；非坏帧数 */
    uint32_t tx_frames;         /**< 成功发出的帧数                  */
    uint32_t tx_busy;           /**< HAL 报 BUSY（描述符未就绪）     */
    uint32_t tx_timeout;        /**< 发送超时                        */
    uint32_t tx_too_long;       /**< 帧长超过单缓冲上限，无法发送    */
    uint32_t dma_errors;        /**< DMA 报错次数（IRQ 累计）        */
    uint32_t last_hal_error, last_dma_error, last_dma_status, last_error_ms;
    uint32_t hal_error_or, dma_error_or;
    uint32_t rx_buffer_unavailable, rx_watchdog, tx_early;
    uint32_t fatal_bus_errors, rx_process_stopped, tx_process_stopped, dma_other;
} amr_eth_stats_t;

/** @brief 取诊断计数（只读，随时可调）。 */
const amr_eth_stats_t *amr_ethernetif_stats(void);

/* ------------------------------------------------------------------ */
/* 生命周期                                                            */
/* ------------------------------------------------------------------ */

/**
 * @brief 平台侧初始化：创建 RX 信号量与接收任务。
 *
 * **必须在 vTaskStartScheduler() 之前调用**（静态创建，不依赖调度器）。
 * 与 LwIP 的 netif 初始化 separate：本函数只管 RTOS 侧资源，
 * amr_ethernetif_init() 才碰硬件。
 */
amr_rc_t amr_ethernetif_platform_init(void);

/**
 * @brief LwIP 的 netif 初始化回调，传给 netif_add()。
 */
err_t amr_ethernetif_init(struct netif *netif);

/**
 * @brief 创建以太网接收任务（绑定到具体 netif）。
 *
 * 必须晚于 amr_ethernetif_platform_init() 与 netif_add()：
 * 前者提供信号量，后者构造 netif。
 */
amr_rc_t amr_ethernetif_start(struct netif *netif);

/**
 * @brief 轮询 PHY，更新链路状态与 MAC 速率/双工。
 *
 * 由 L1 链路监视任务周期调用（不放在 ISR；PHY 是 MDIO 慢速总线）。
 */
void amr_ethernet_link_check(struct netif *netif);

#endif /* AMR_ETHERNETIF_H */
