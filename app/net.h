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

/**
 * @brief 把一段调试输出按「行」发成 UDP 报文。
 *
 * 供 printf 重定向（main.c 的 _write）调用，用来替代那根短的 USB-TTL 线。
 * 内部自行做行缓冲：遇 '\n' 才发一个报文，因此电脑侧收到的**一行一包**，
 * 直接 nc/脚本就能看，不需要自己拼行。
 *
 * @param buf  待输出数据（printf 给的片段，可能不含换行）
 * @param len  字节数
 * @return true  = 已交给网络（或已缓冲），调用方不必再走串口
 *         false = 网络尚不可用（上电早期 / 网线未插），**调用方必须回退串口**，
 *                 否则开机阶段的日志会静默丢失
 *
 * 线程安全：用的是 LwIP socket API（`LWIP_SOCKET=1`），可从任意任务调用，
 * 且 socket 已设为非阻塞 —— 不会把调用任务卡住。
 * **不得在中断里调用。**
 */
bool amr_net_log_write(const char *buf, int len);

/**
 * @brief 取日志出口的累计统计。
 *
 * @param sent    已成功发出的**行**数（可为 NULL）
 * @param failed  **改走串口回退**的行数（可为 NULL）
 *
 * failed 的两种来源：单行超过 AMR_NET_LOG_LINE_MAX，或发送失败。
 * 发送失败后本模块返回 false，调用方会**整段回退串口** ——
 * 所以 failed 增长**不代表日志丢了**，只代表它没走网口。
 *
 * ⚠️ 但它仍然值得盯：**典型的失败窗口是上电早期**（网卡已 up、ARP 还没
 *    解析出对端 MAC，LwIP 待发队列溢出）。那段时间的日志会出现在**串口**
 *    上而不是这里 —— 调启动问题时记得把串口接上。
 *
 * ⚠️ 网络未就绪时的回退**不计入**这里（那是预期行为，不是异常）。
 */
void amr_net_log_stats(uint32_t *sent, uint32_t *failed);

#endif /* AMR_NET_H */
