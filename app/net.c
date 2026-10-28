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
#ifndef AMR_ENABLE_VELOCITY_TOPICS
#define AMR_ENABLE_VELOCITY_TOPICS 0
#endif

#include "lwip/opt.h"
#include "lwip/init.h"
#include "lwip/tcpip.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/sockets.h"

#include "FreeRTOS.h"
#include "task.h"

#include "ethernetif.h"

#include <stdio.h>

/* ------------------------------------------------------------------ */
/* 网络参数（固定 IP）                                                 */
/*                                                                     */
/* 后续应改从参数区读取（storage_service），此处先固化便于联调。        */
/*                                                                     */
/* ⚠️ **网段只在这一个地方写**：本机 IP、网关、以及下面日志的广播地址   */
/*    都引用 AMR_NET_SUBNET_*。改网段时**只改这三行**，不要只改 IP ——   */
/*    否则日志会广播到别的网段去，现象是"板子活着但一条日志都收不到"，  */
/*    而 ping 又是通的，很难往这儿想。                                  */
/* ------------------------------------------------------------------ */

#define AMR_NET_SUBNET_A    192U
#define AMR_NET_SUBNET_B    168U
#define AMR_NET_SUBNET_C    58U      /* <== 改网段只改这一个数 */

#define AMR_NET_IP_A        AMR_NET_SUBNET_A
#define AMR_NET_IP_B        AMR_NET_SUBNET_B
#define AMR_NET_IP_C        AMR_NET_SUBNET_C
#define AMR_NET_IP_D        100U

#define AMR_NET_MASK_A      255U
#define AMR_NET_MASK_B      255U
#define AMR_NET_MASK_C      255U
#define AMR_NET_MASK_D      0U

#define AMR_NET_GW_A        AMR_NET_SUBNET_A
#define AMR_NET_GW_B        AMR_NET_SUBNET_B
#define AMR_NET_GW_C        AMR_NET_SUBNET_C
#define AMR_NET_GW_D        1U

/* ------------------------------------------------------------------ */
/* 句柄                                                                */
/* ------------------------------------------------------------------ */

static struct netif s_netif;

static StaticTask_t s_link_tcb;
static StackType_t  s_link_stack[384];   /* 384 字 = 1.5 KB */

/* ------------------------------------------------------------------ */
/* 调试日志的 UDP 出口                                                 */
/*                                                                     */
/* 目的：替代那根很短的 USB-TTL 线，电脑在网线另一头就能看日志。        */
/* 一行一个报文 —— 接收端不必自己拼行。                                */
/*                                                                     */
/* 最后那个字节 AMR_NET_LOG_DST_D 决定发给谁：                          */
/*                                                                     */
/*   101 = 单播到该电脑（**2026-09-30 改，当前值**；已实测可正常接收）   */
/*         **上车用这个**：这条百兆链上跑着 micro-ROS 控制指令           */
/*         （100 Hz、p99 <10ms），广播是给全网的噪音。                   */
/*                                                                     */
/*   255 = 本网段广播                                                   */
/*         台架图省事时可用（电脑不用告诉板子自己的地址）。              */
/*         但**每个日志包都会进入整个车域网的广播域** —— 车上的雷达、    */
/*         扫码器、主控都会收到并处理它，即使它们并不关心。              */
/*         （顺带：用接收工具看广播时，工具要绑 `0.0.0.0` —— Windows 上  */
/*           绑了具体 IP 的 socket 常常收不到广播。单播没有这个限制。）  */
/*                                                                     */
/* 流量本身很小（诊断行 1 Hz、约 300 字节 => 约 2.4 kbit/s），风险不在   */
/* 带宽，而在**异常时的打印风暴**（某处循环报错）——那时广播会持续打扰    */
/* 雷达/扫码器，单播不会。                                              */
/*                                                                     */
/* ⚠️ 改这里有连带：单播地址必须等于**跑监听那台机器**的 IP。           */
/* 观测手段：诊断行里的 logs=sent/dropped，drop 持续增长即说明发不过来。 */
/*                                                                     */
/* ⚠️ 端口 9999 是随手取的，**不要和 micro-ROS 的 UDP 端口撞车**。      */
/* ------------------------------------------------------------------ */

#define AMR_NET_LOG_PORT      9999

#define AMR_NET_LOG_DST_A     AMR_NET_SUBNET_A
#define AMR_NET_LOG_DST_B     AMR_NET_SUBNET_B
#define AMR_NET_LOG_DST_C     AMR_NET_SUBNET_C
#define AMR_NET_LOG_DST_D     101U   /* 单播到电脑 192.168.58.101；255 = 本网段广播 */

/** 单行上限。诊断行最长约 120 字符，256 留足余量。 */
#define AMR_NET_LOG_LINE_MAX  256u

static int  s_log_sock = -1;
static struct sockaddr_in s_log_dst;

static char     s_log_line[AMR_NET_LOG_LINE_MAX];
static uint16_t s_log_len;

/** 统计：发了多少行、有多少行**改走串口回退**了（见 amr_net_log_write）。 */
static uint32_t s_log_failed;
static uint32_t s_log_sent;

/* ------------------------------------------------------------------ */
/* 链路监视任务                                                        */
/*                                                                     */
/* 周期读 PHY。MDIO 是慢速总线（一次读几十微秒），放任务里轮询即可；    */
/* 1 Hz 的响应速度对"插网线后多久能 ping 通"完全够用。                 */
/* ------------------------------------------------------------------ */

/**
 * @brief 建日志出口 socket（只建一次）。
 *
 * **必须在本任务里建、不能在 amr_net_start() 里建**：
 * lwip_socket() 会向 tcpip 线程投递并等待回复，而 amr_net_start() 是在
 * vTaskStartScheduler() **之前**跑的 —— 那时 tcpip 线程还没被调度过，
 * 调用会永久阻塞。本任务跑起来时调度器已经在了，才是安全的时点。
 */
static void log_sock_ensure(void)
{
    int nb = 1;

    if (s_log_sock >= 0) {
        return;
    }

    s_log_sock = lwip_socket(AF_INET, SOCK_DGRAM, 0);
    if (s_log_sock < 0) {
        return;                        /* 建不出来下次再试 */
    }

    /* 非阻塞：发送失败就丢这一行并记数，绝不把调用任务卡住。 */
    (void)lwip_ioctl(s_log_sock, FIONBIO, &nb);

    s_log_dst.sin_family      = AF_INET;
    s_log_dst.sin_port        = lwip_htons((uint16_t)AMR_NET_LOG_PORT);
    s_log_dst.sin_addr.s_addr = lwip_htonl(
        ((uint32_t)AMR_NET_LOG_DST_A << 24) |
        ((uint32_t)AMR_NET_LOG_DST_B << 16) |
        ((uint32_t)AMR_NET_LOG_DST_C << 8)  |
        ((uint32_t)AMR_NET_LOG_DST_D));
}

static void link_monitor_task(void *argument)
{
    struct netif *netif = (struct netif *)argument;
    TickType_t last_wake = xTaskGetTickCount();

    /* 第一拍就把 socket 建好（此时调度器已运行），后续日志才有出口。 */
    if(!AMR_ENABLE_VELOCITY_TOPICS){log_sock_ensure();}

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

/* ------------------------------------------------------------------ */
/* 调试日志出口                                                        */
/* ------------------------------------------------------------------ */

bool amr_net_log_write(const char *buf, int len)
{
#if AMR_ENABLE_VELOCITY_TOPICS
    /* v0.4 uses read-only ROS diagnostics. Return to the existing UART path;
     * never create/send to the historical hard-coded PC UDP log destination. */
    (void)buf;(void)len;return false;
#endif
    bool all_ok = true;
    int  i;

    /* 网络没起来就交回调用方走串口 —— 上电早期的日志一条都不能丢。 */
    if ((s_log_sock < 0) ||
        !netif_is_up(&s_netif) || !netif_is_link_up(&s_netif)) {
        return false;
    }

    if ((buf == NULL) || (len <= 0)) {
        return true;
    }

    for (i = 0; i < len; i++) {
        const char c = buf[i];

        if (s_log_len < (uint16_t)(AMR_NET_LOG_LINE_MAX - 1u)) {
            s_log_line[s_log_len++] = c;
        } else {
            /* 单行超长（理论上不该发生）：丢掉多出的字节，但记数。 */
            s_log_failed++;
            all_ok = false;
        }

        if (c == '\n') {
            const int n = lwip_sendto(s_log_sock, s_log_line, s_log_len,
                                      MSG_DONTWAIT,
                                      (const struct sockaddr *)&s_log_dst,
                                      (socklen_t)sizeof(s_log_dst));
            if (n < 0) {
                /* ⚠️ **不要让这一行静默消失**。
                   最典型的场景是**启动早期**：网卡已 up，但 ARP 还没解析出
                   对端的 MAC，LwIP 的待发队列会溢出 —— 丢掉的恰恰是
                   "开机阶段发生了什么"那段最该看的日志。
                   ⇒ 计一次失败，并让本函数返回 false，调用方（_write）
                     会整段回退到串口。**宁可重复，不可丢。** */
                s_log_failed++;
                all_ok = false;
            } else {
                s_log_sent++;
            }
            s_log_len = 0u;
        }
    }

    return all_ok;
}

void amr_net_log_stats(uint32_t *sent, uint32_t *failed)
{
    /* 两个计数器都是本文件内的单调递增计数，32 位读写在 Cortex-M4 上
       是单指令的，不需要临界区。 */
    if (sent != NULL) {
        *sent = s_log_sent;
    }
    if (failed != NULL) {
        *failed = s_log_failed;
    }
}
