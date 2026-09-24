/**
 * @file    net.c
 * @brief   LwIP 初始化与网卡挂载。
 *
 * 本文件只做「把网络跑起来」，不含任何业务逻辑 —— 话题、命令解析、
 * 状态上报都在 services/ 与 app/app_bridge.c 里。
 *
 * 静态 IP 而非 DHCP：车体固件一旦上电就该是可寻址的，不能依赖网络里
 * 恰好有 DHCP 服务器。地址冲突由部署流程保证（见 5.7）。
 */

#include "net.h"

#include "lwip/opt.h"
#include "lwip/init.h"
#include "lwip/tcpip.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"

#include "FreeRTOS.h"
#include "task.h"

#include "ethernetif.h"

#include <stdio.h>

/* ------------------------------------------------------------------ */
/* 网络参数（固定 IP）                                                 */
/*                                                                     */
/* 后续应改从参数区读取（storage_service），此处先固化便于 P3 联调。    */
/* ------------------------------------------------------------------ */

#define AMR_NET_IP_A        192U
#define AMR_NET_IP_B        168U
#define AMR_NET_IP_C        1U
#define AMR_NET_IP_D        100U

#define AMR_NET_MASK_A      255U
#define AMR_NET_MASK_B      255U
#define AMR_NET_MASK_C      255U
#define AMR_NET_MASK_D      0U

#define AMR_NET_GW_A        192U
#define AMR_NET_GW_B        168U
#define AMR_NET_GW_C        1U
#define AMR_NET_GW_D        1U

/* ------------------------------------------------------------------ */
/* 句柄                                                                */
/* ------------------------------------------------------------------ */

static struct netif s_netif;

static StaticTask_t s_link_tcb;
static StackType_t  s_link_stack[384];   /* 384 字 = 1.5 KB */

/* ------------------------------------------------------------------ */
/* 链路监视任务                                                        */
/*                                                                     */
/* 周期读 PHY。MDIO 是慢速总线（一次读几十微秒），放任务里轮询即可；    */
/* 1 Hz 的响应速度对"插网线后多久能 ping 通"完全够用。                 */
/* ------------------------------------------------------------------ */

static void link_monitor_task(void *argument)
{
    struct netif *netif = (struct netif *)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        amr_ethernet_link_check(netif);
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000));
    }
}

/* ------------------------------------------------------------------ */
/* 启动                                                                */
/* ------------------------------------------------------------------ */

amr_rc_t amr_net_start(void)
{
    ip4_addr_t ip;
    ip4_addr_t mask;
    ip4_addr_t gw;

    /* ---- 1. 平台侧资源（RX 信号量，静态创建）---- */
    if (amr_ethernetif_platform_init() != AMR_OK) {
        printf("[net] eth platform init failed (DMA buffer not in SRAM?)\n");
        return AMR_ERR_FAULT;
    }

    /* ---- 2. 启动 LwIP 内核（创建 tcpip 线程）---- */
    tcpip_init(NULL, NULL);

    /* ---- 3. 挂网卡 ---- */
    IP4_ADDR(&ip,   AMR_NET_IP_A,   AMR_NET_IP_B,   AMR_NET_IP_C,   AMR_NET_IP_D);
    IP4_ADDR(&mask, AMR_NET_MASK_A, AMR_NET_MASK_B, AMR_NET_MASK_C, AMR_NET_MASK_D);
    IP4_ADDR(&gw,   AMR_NET_GW_A,   AMR_NET_GW_B,   AMR_NET_GW_C,   AMR_NET_GW_D);

    if (netif_add(&s_netif, &ip, &mask, &gw, NULL,
                  amr_ethernetif_init, tcpip_input) == NULL) {
        printf("[net] netif_add failed\n");
        return AMR_ERR_IO;
    }

    netif_set_default(&s_netif);

    /* 这里**刻意不调用 netif_set_up()**：
       链路还没协商完，提前 up 会让 LwIP 往外发 ARP 却发不出去。
       由 amr_ethernet_link_check() 在 PHY 报链路通之后再置 up。 */

    /* ---- 4. 接收任务 ---- */
    if (amr_ethernetif_start(&s_netif) != AMR_OK) {
        printf("[net] eth rx task create failed\n");
        return AMR_ERR_IO;
    }

    /* ---- 5. 链路监视任务 ---- */
    if (xTaskCreateStatic(link_monitor_task,
                          "link_mon",
                          (uint32_t)(sizeof(s_link_stack) / sizeof(StackType_t)),
                          &s_netif,
                          tskIDLE_PRIORITY + 1U,
                          s_link_stack,
                          &s_link_tcb) == NULL) {
        printf("[net] link monitor task create failed\n");
        return AMR_ERR_IO;
    }

    printf("[net] ip = %u.%u.%u.%u/%u.%u.%u.%u\n",
           (unsigned)AMR_NET_IP_A, (unsigned)AMR_NET_IP_B,
           (unsigned)AMR_NET_IP_C, (unsigned)AMR_NET_IP_D,
           (unsigned)AMR_NET_MASK_A, (unsigned)AMR_NET_MASK_B,
           (unsigned)AMR_NET_MASK_C, (unsigned)AMR_NET_MASK_D);

    return AMR_OK;
}

struct netif *amr_net_netif(void)
{
    return &s_netif;
}
