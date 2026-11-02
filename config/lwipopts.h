/*
 * lwipopts.h —— AMR 驱动板固件
 * ---------------------------------------------------------------------------
 * 基线取自硬石 ETH-005 示例（STM32 官方 LwIP_TCP_Echo_Server 模板），
 * 但那份是**裸机配置**，我们跑 FreeRTOS + micro-ROS，必须改。
 *
 * 改动点用 [AMR] 标注，每条都给出理由与依据章节。
 */

#ifndef __LWIPOPTS_H__
#define __LWIPOPTS_H__

/* ================================================================== */
/* 操作系统模式 —— 三条最关键的改动                                    */
/* ================================================================== */

/* [AMR-1] 裸机 -> RTOS。
 *   硬石示例是 NO_SYS=1（裸机，靠 sys_check_timeouts() 轮询）。
 *   我们跑 FreeRTOS，必须改为 0，并补上 LwIP 的 OS 适配层
 *   （硬石把该文件删了，已从 ST 官方取回后重写为裸 FreeRTOS 版，
 *     见 comm/lwip_port/sys_arch.c）。
 *   依据：DEVELOPMENT_GUIDE.md 5.7。 */
#define NO_SYS                      0

/* [AMR-2] RTOS 下必须开启任务/中断间保护。
 *   裸机时这条没意义，RTOS 下关掉会在缓冲分配时产生竞态。 */
#define SYS_LIGHTWEIGHT_PROT        1

/* [AMR-3] micro-ROS 的 UDP transport 用的是 **socket API**。
 *   硬石示例为了省 Flash 把这两个都关了，直接编 micro-ROS 会链接失败。
 *   LWIP_SOCKET 依赖 LWIP_NETCONN，必须同时打开。
 *   依据：5.7「LwIP 配置」一节。 */
#define LWIP_NETCONN                1
#define LWIP_SOCKET                 1

/* ================================================================== */
/* 网络协议开关                                                        */
/* ================================================================== */

#define LWIP_IPV4                   1
#define LWIP_IPV6                   0

#define LWIP_UDP                    1
#define LWIP_ICMP                   1     /* ping 是最快的"链路通不通"判据 */
#define LWIP_RAW                    0
#define LWIP_DNS                    0     /* 全部固定 IP，不需要域名 */
#define LWIP_AUTOIP                 0

/* [AMR-4] 默认关闭TCP；AMR_ENABLE_BMS_TCP独立构建选项启用AX-RE1连接。
 *   主链路是 UDP（micro_ros_agent udp4），连通性用 ping（ICMP）验证，
 *   两条路都不需要 TCP。关掉可省约 15~20 KB Flash 与 8 KB RAM ——
 *   在 192 KB 的板子上，这笔钱要留给 micro-ROS 静态池（见 5.8）。
 *
 *   将来若确实需要（例如走 TCP 的调试 shell），把这里改回 1、
 *   并恢复下面「TCP 参数」一节的取值即可。LwIP 的 sanity check 会在
 *   编译期就拦住配错的组合，不会留到运行期才发现。 */
#if defined(AMR_ENABLE_BMS_TCP) && AMR_ENABLE_BMS_TCP
#define LWIP_TCP                    1
#else
#define LWIP_TCP                    0
#endif

/* [AMR-5] 固定 IP，关掉 DHCP。依据：5.7「LWIP_DHCP = Disabled」。 */
#define LWIP_DHCP                   0

/* 用固定 IP 时这几个回调没必要 */
#define LWIP_NETIF_HOSTNAME         0
#define LWIP_NETIF_STATUS_CALLBACK  1     /* 链路 up/down 要能上报（诊断用） */
#define LWIP_NETIF_LINK_CALLBACK    1

/* ================================================================== */
/* 内存池                                                              */
/* ================================================================== */

#define MEM_ALIGNMENT               4
#define MEM_SIZE                    (16 * 1024)   /* [AMR-6] 10K -> 16K，见 5.8 预算 */

#define MEMP_NUM_PBUF               12
#define MEMP_NUM_RAW_PCB            0
#define MEMP_NUM_UDP_PCB            15            /* [AMR-7] 6 -> 15，5.7 明确要求 */
#if LWIP_TCP
#define MEMP_NUM_TCP_PCB            4 /* 单BMS连接，余量用于重连及TIME_WAIT */
#define MEMP_NUM_TCP_SEG            16
#else
#define MEMP_NUM_TCP_PCB            0
#define MEMP_NUM_TCP_SEG            0
#endif
#if defined(AMR_OTA_TCP_RESOURCES) && AMR_OTA_TCP_RESOURCES
/* Isolated readonly bringup budget: one listener, one accepted connection,
 * and reconnect headroom. This does NOT create a listener or task. */
#undef MEMP_NUM_TCP_PCB
#define MEMP_NUM_TCP_PCB            6
#define MEMP_NUM_TCP_PCB_LISTEN     1
#else
#define MEMP_NUM_TCP_PCB_LISTEN     0
#endif
#define MEMP_NUM_SYS_TIMEOUT        12            /* RTOS 下 sys_timeouts 也走这里 */
#define MEMP_NUM_NETBUF             12 /* UDP mailbox=6; burst + send/receive headroom */
#if defined(AMR_OTA_TCP_RESOURCES) && AMR_OTA_TCP_RESOURCES
#define MEMP_NUM_NETCONN            8
#else
#define MEMP_NUM_NETCONN            4
#endif

#define PBUF_POOL_SIZE              16            /* [AMR-6] 8 -> 16，micro-ROS 收发密集 */
#define PBUF_POOL_BUFSIZE           512           /* 分链pbuf；UDP报文可跨多个pbuf */

#define UDP_TTL                     255

/* ================================================================== */
/* TCP 参数 —— 仅在 LWIP_TCP 打开时生效                                */
/*                                                                     */
/* 注意事项（重新启用时务必看）：                                       */
/*   LwIP 要求 TCP_SND_QUEUELEN >= 2*(TCP_SND_BUF/TCP_MSS)，            */
/*   且 TCP_SNDQUEUELOWAT < TCP_SND_QUEUELEN。配错会在 init.c 的       */
/*   sanity check 直接编译报错 —— 这是好事，不是麻烦。                 */
/* ================================================================== */

#if LWIP_TCP
#define TCP_MSS                     (1500 - 40)
#define TCP_TTL                     255
#define TCP_QUEUE_OOSEQ             0
#define TCP_SND_BUF                 (4 * TCP_MSS)
#define TCP_SND_QUEUELEN            (4 * TCP_SND_BUF / TCP_MSS)
#define TCP_WND                     (2 * TCP_MSS)
#endif /* LWIP_TCP */

/* ================================================================== */
/* LwIP 内核任务（RTOS 模式必需）                                      */
/* ================================================================== */

#define TCPIP_THREAD_NAME           "tcpip"

/* ⚠️ 这个值的单位是**字节**，不是字 —— 与 LwIP 的契约一致。
 *
 *   sys_thread_new() 的 stacksize 参数按字节语义（LwIP 文档写明），
 *   comm/lwip_port/sys_arch.c 里会除以 sizeof(StackType_t) 换算成字数。
 *
 *   这里曾经写 768 并注释为"768 字 = 3072 字节"，与实际语义**恰好相反**，
 *   结果 tcpip 线程只拿到 768 **字节**栈，比本意小 4 倍。
 *   这类"注释与代码单位相反"的缺陷不会编译报错，只会在运行期表现为随机
 *   栈溢出；而 configCHECK_FOR_STACK_OVERFLOW 必须真的溢出过一次才会报，
 *   所以极难定位。
 *
 *   3072 字节 = 768 字，即原本想要的 3 KB。
 *   上板后可用 uxTaskGetStackHighWaterMark 实测，再决定能否缩减。 */
#define TCPIP_THREAD_STACKSIZE      3072
#define TCPIP_MBOX_SIZE             6

/* TCPIP 线程优先级：必须**高于** MicroRosTask，否则 socket 调用会被饿死。
 * 对照第 6 章的任务优先级映射。 */
#define TCPIP_THREAD_PRIO           3

#define DEFAULT_UDP_RECVMBOX_SIZE   6
#if LWIP_TCP
#define DEFAULT_TCP_RECVMBOX_SIZE   4
#else
#define DEFAULT_TCP_RECVMBOX_SIZE   0
#endif
#if defined(AMR_OTA_TCP_RESOURCES) && AMR_OTA_TCP_RESOURCES
/* lwip_listen allocates this mailbox; sys_mbox_new rejects size <= 0.
 * One pending connection matches the single-client QUERY service. */
#define DEFAULT_ACCEPTMBOX_SIZE     1
#else
#define DEFAULT_ACCEPTMBOX_SIZE     0
#endif
#define DEFAULT_THREAD_STACKSIZE    512
#define DEFAULT_THREAD_PRIO         2

/* ================================================================== */
/* socket 选项                                                         */
/* ================================================================== */

/* [AMR-8] 必须开启。
 *   micro-ROS 的 UDP transport 依赖 socket 接收超时（recv 不阻塞死等），
 *   官方 STM32 集成说明里明确列为必需项。
 *   不开的症状：接收行为异常、任务卡死在 recv 上。依据：5.7。 */
#define LWIP_SO_RCVTIMEO            1

/* [AMR-8b] 发送超时**必须保持关闭** —— 这是 LwIP 2.1.2 的一个上游缺陷。
 *
 *   priv/api_msg.h 第 126~136 行把 `msg.sd` 成员包在 `#if LWIP_TCP` 里；
 *   而 api_lib.c 第 204~213 行的使用处**只看 LWIP_SO_SNDTIMEO**：
 *
 *       #if LWIP_SO_SNDTIMEO || LWIP_SO_LINGER
 *         msg.sd.time_started = sys_now();     <-- 此时 msg.sd 不存在
 *       ...
 *
 *   于是「LWIP_TCP=0 + LWIP_SO_SNDTIMEO=1」这个组合直接编译报错
 *   "union has no member named 'sd'"。
 *
 *   我们既不需要它（UDP 无发送窗口，micro-ROS 只依赖接收超时），
 *   所以关掉即可，无需为此把 TCP 重新打开。 */
#if defined(AMR_OTA_TCP_RESOURCES) && AMR_OTA_TCP_RESOURCES
#define LWIP_SO_SNDTIMEO            1
#else
#define LWIP_SO_SNDTIMEO            0
#endif
#if LWIP_TCP
#define LWIP_SO_LINGER              1 /* BMS socket使用linger=0，关闭不等待待发数据 */
#else
#define LWIP_SO_LINGER              0
#endif

#define LWIP_SO_RCVBUF              1

/* [AMR-9] 用系统（newlib）提供的 struct timeval，不让 LwIP 自己定义。
 *
 *   否则会与 newlib 的定义冲突，报 "redefinition of 'struct timeval'"。
 *   这条正是 sockets.h 第 515 行注释所指的做法：
 *     "if you want to use the struct timeval provided by your system,
 *      set this to 0 and include <sys/time.h> in cc.h"
 *   对应的 include 见 comm/lwip_port/arch/cc.h。 */
#define LWIP_TIMEVAL_PRIVATE        0

/* ================================================================== */
/* 硬件校验和                                                          */
/* ================================================================== */

/* STM32F4 的 MAC 支持 IP/UDP/ICMP 校验和硬件计算，省 CPU。 */
#define CHECKSUM_BY_HARDWARE

#ifdef CHECKSUM_BY_HARDWARE
  #define CHECKSUM_GEN_IP       0
  #define CHECKSUM_GEN_UDP      0
  #define CHECKSUM_GEN_TCP      0
  #define CHECKSUM_GEN_ICMP     0
  #define CHECKSUM_CHECK_IP     0
  #define CHECKSUM_CHECK_UDP    0
  #define CHECKSUM_CHECK_TCP    0
  #define CHECKSUM_CHECK_ICMP   0
#else
  #define CHECKSUM_GEN_IP       1
  #define CHECKSUM_GEN_UDP      1
  #define CHECKSUM_GEN_TCP      1
  #define CHECKSUM_GEN_ICMP     1
  #define CHECKSUM_CHECK_IP     1
  #define CHECKSUM_CHECK_UDP    1
  #define CHECKSUM_CHECK_TCP    1
  #define CHECKSUM_CHECK_ICMP   1
#endif

/* ================================================================== */
/* 统计与诊断                                                          */
/* ================================================================== */

/* [AMR-10] 打开统计。
 *   丢包 / 内存池耗尽这类问题，没有计数器就只能靠猜；
 *   代价是几 KB Flash，对"成熟可靠"的目标值得。 */
#define LWIP_STATS                  1
#define LWIP_STATS_DISPLAY          0     /* 不在固件里做文本格式化输出 */
#define MEMP_STATS                  1
#define MIB2_STATS                  0
#define LINK_STATS                  1
#define IP_STATS                    1
#define ICMP_STATS                  1
#define UDP_STATS                   1
#define TCP_STATS                   0
#define MEM_STATS                   1
#define SYS_STATS                   1

/* ================================================================== */
/* 其它                                                                */
/* ================================================================== */

#define LWIP_CHKSUM_ALGORITHM       3
#define LWIP_RAND()                 ((u32_t)rand())

#define LWIP_NETIF_API              0
#define LWIP_SINGLE_NETIF           1

#endif /* __LWIPOPTS_H__ */
