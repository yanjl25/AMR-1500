/**
 * @file    net.h
 * @brief   网络启动入口（LwIP 初始化 + 网卡挂载 + 链路监视）。
 */
#ifndef AMR_NET_H
#define AMR_NET_H

#include "lwip/netif.h"

#include "amr_types.h"

/**
 * @brief 启动 LwIP 与以太网。
 *
 * 做的事，顺序不能乱：
 *   1. amr_ethernetif_platform_init()  创建 RX 信号量（静态）
 *   2. tcpip_init()                    启动 LwIP 内核线程
 *   3. netif_add()                     挂网卡（内部会初始化 ETH 硬件）
 *   4. 创建 RX 任务与链路监视任务
 *
 * 必须在 vTaskStartScheduler() 之前调用（创建任务本身不依赖调度器，
 * 但 LwIP 内核线程要从调度器启动后才会跑）。
 */
amr_rc_t amr_net_start(void);

/** @brief 取网卡句柄（诊断 / 后续 micro-ROS transport 需要）。 */
struct netif *amr_net_netif(void);

#endif /* AMR_NET_H */
