/**
 * @file    ethernetif.c
 * @brief   STM32F407 + LAN8720A 的 LwIP 网卡驱动（netif 层）。
 *
 * ===========================================================================
 * 一、中断模型：ISR 只发信号，所有 LwIP 调用都在任务上下文
 * ===========================================================================
 *
 *      ETH 中断 ──► HAL_ETH_IRQHandler ──► HAL_ETH_RxCpltCallback
 *                                              │ 只做一件事：
 *                                              │ xSemaphoreGiveFromISR()
 *                                              ▼
 *                                      eth_rx_task（任务）
 *                                              │
 *                                              ▼
 *                                      HAL_ETH_ReadData → netif->input()
 *
 *   这样做的理由（ADR-0001 C4 / 5.2 四条禁令）：
 *     LwIP 的 tcpip 层不是可重入的，从 ISR 直接调用会踩坏内核；
 *     而把全部处理挪到任务里去，就从根本上绕开了"以太网中断优先级
 *     必须低于 configMAX_SYSCALL_INTERRUPT_PRIORITY"这类易错约束 ——
 *     优先级配错也不会破坏内核（最多影响实时性）。
 *
 * ===========================================================================
 * 二、缓冲区归属：RX 用"拷贝"，TX 压成单段
 * ===========================================================================
 *
 *   RX：DMA 的接收缓冲来自一块**静态裸缓冲池**，在 HAL_ETH_RxLinkCallback
 *       里立刻拷贝进 LwIP 的 pbuf。不复用 ST 官方的零拷贝方案，原因：
 *         - 零拷贝把 DMA 缓冲和 LwIP pbuf 池绑死。pbuf 池一耗尽，
 *           RxAllocCallback 返回 NULL，DMA 的接收描述符就再也装不上缓冲，
 *           **整条接收链路停摆**，直到有 pbuf 被释放 —— 一个内存压力问题
 *           直接升级成链路中断。
 *         - 拷贝版两层缓冲各自独立调优，DMA 侧的供给永远不受上层影响。
 *       代价是每包一次 memcpy，在 100 Hz、几百字节的流量下可以忽略。
 *
 *   TX：把 pbuf 链**压成一段**连续的静态缓冲再交给 DMA。这不是为了省事，
 *       而是因为 HAL_ETH_Transmit() 等待的是**第一个**发送描述符的 OWN 位
 *       清零（见 stm32f4xx_hal_eth.c:988）。多描述符链时"首个描述符发完"
 *       并不等于"整帧发完"，此时缓冲不能安全复用；压成单段后两者恰好等价，
 *       判定精确。串行化由 LwIP 的 tcpip 单线程上下文天然保证。
 *
 * ===========================================================================
 * 三、本 HAL 版本的两个硬约束（不看清楚必踩）
 * ===========================================================================
 *
 *   1. ETH_InitTypeDef 里**没有**静态 RX 缓冲字段（只有 RxBuffLen）。
 *      DMA 的接收缓冲只能由 HAL_ETH_RxAllocateCallback 提供。
 *   2. 该 HAL 的弱默认实现**不设置 *buff**（只 UNUSED）。若不提供强定义，
 *      stm32f4xx_hal_eth.c:1214 处送入的是**未初始化的局部变量**，
 *      DMA 会朝野地址写 —— 表现为随机的 HardFault 或静默数据损坏。
 *      所以这两个回调在本项目中是**强制实现**，不是可选优化。
 *
 * 依据：DEVELOPMENT_GUIDE.md 5.7 / 5.8、ADR-0001 C4。
 */

#include "ethernetif.h"

#include "lwip/opt.h"
#include "lwip/def.h"
#include "lwip/mem.h"
#include "lwip/pbuf.h"
#include "lwip/stats.h"
#include "lwip/snmp.h"
#include "lwip/ethip6.h"
#include "netif/etharp.h"
#include "netif/ethernet.h"

#include "stm32f4xx_hal.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* 可调参数                                                            */
/* ------------------------------------------------------------------ */

/** netif 名字（LwIP 里显示为 "am0"）。 */
#define AMR_IFNAME0 'a'
#define AMR_IFNAME1 'm'

/** PHY 地址。LAN8720A 由 RXER/PHYAD0 引脚在复位时锁存，本板为 0。 */
#define AMR_ETH_PHY_ADDR        0x00U

/** MTU。以太网标准载荷上限。 */
#define AMR_ETH_MTU             1500U

/**
 * DMA 接收缓冲数量。
 *
 * HAL 自身的约束是：[ETH_RX_DESC_CNT, 2×ETH_RX_DESC_CNT]。
 * 取上界 2×4 = 8 是有理由的：缓冲按**轮转**发放，没有空闲链表，
 * 因此必须保证"一轮补装描述符时不会把仍被其它描述符持有的缓冲再发出去"。
 * 任意时刻被持有的缓冲最多等于描述符数量，故数量翻倍即可保证安全。
 */
#define AMR_ETH_RX_BUF_CNT      8U

/** 单个 DMA 接收缓冲长度。取整帧上限，保证一帧只落一个缓冲。 */
#define AMR_ETH_RX_BUF_LEN      1536U

/** 发送缓冲长度。与接收同宽，容纳任意合法以太帧。 */
#define AMR_ETH_TX_BUF_LEN      1536U

/** 发送完成等待超时（ms）。 */
#define AMR_ETH_TX_TIMEOUT_MS   20U

/** 128 KB 主 SRAM 的地址区间，用于开机自检（见 ram_is_dma_reachable）。 */
#define AMR_SRAM_BASE           0x20000000UL
#define AMR_SRAM_SIZE           (128UL * 1024UL)

/** CCM 区间。DMA 不可达，开机自检要确认缓冲没落到这里。 */
#define AMR_CCM_BASE            0x10000000UL

/* LAN8720A 寄存器（只列用到的，避免依赖厂商 BSP 头） */
#define LAN8720A_BCR            0x00U
#define LAN8720A_BSR            0x01U
#define LAN8720A_PHYSCSR        0x1FU

/* BCR 位（IEEE 802.3 标准定义） */
#define PHY_BCR_RESET           0x8000U
#define PHY_BCR_ANEGO           0x1000U
#define PHY_BCR_POWER_DOWN      0x0800U
#define PHY_BCR_ISOLATE         0x0400U
#define PHY_BCR_ANRESTART       0x0200U
#define PHY_BCR_SPEED_LSB       0x2000U

/* PHYSCSR 位（LAN8720A 专有状态寄存器） */
#define PHYSCSR_ANEGO_DONE      0x1000U
#define PHYSCSR_SPEED_MASK      0x001CU
#define PHYSCSR_10BT_HD         0x0004U
#define PHYSCSR_10BT_FD         0x0014U
#define PHYSCSR_100BTX_HD       0x0008U
#define PHYSCSR_100BTX_FD       0x0018U

/* ------------------------------------------------------------------ */
/* DMA 描述符与缓冲                                                    */
/*                                                                     */
/* ⚠️ 全部必须落在主 SRAM（0x20000000 起）—— ETH 的 DMA 访问不到 CCM。  */
/*    这些变量在 .bss 里，链接脚本把 .bss 放在 RAM 区，所以默认是对的。  */
/*    开机自检会再确认一次，防止将来有人误加了 section(".ccmram")。     */
/* ------------------------------------------------------------------ */

static ETH_DMADescTypeDef s_rx_desc[ETH_RX_DESC_CNT];
static ETH_DMADescTypeDef s_tx_desc[ETH_TX_DESC_CNT];

/** 接收缓冲池。32 字节对齐，满足 DMA 的对齐要求。 */
static uint8_t s_rx_buf[AMR_ETH_RX_BUF_CNT][AMR_ETH_RX_BUF_LEN]
    __attribute__((aligned(32)));

/** 轮转下标。只在任务上下文（补装描述符时）被改写，无需加锁。 */
static uint32_t s_rx_buf_idx;

/** 发送用线性缓冲。只有 LwIP 的 tcpip 线程会调用发送，天然串行。 */
static uint8_t s_tx_buf[AMR_ETH_TX_BUF_LEN] __attribute__((aligned(32)));

static ETH_HandleTypeDef    s_eth;
static ETH_TxPacketConfig   s_tx_cfg;

static SemaphoreHandle_t    s_rx_sem;
static StaticSemaphore_t    s_rx_sem_buf;
static StaticTask_t         s_rx_task_tcb;
static StackType_t          s_rx_task_stack[512];   /* 512 字 = 2 KB */

static amr_eth_stats_t      s_stats;

/* ------------------------------------------------------------------ */
/* 前向声明                                                            */
/* ------------------------------------------------------------------ */

static void     low_level_init(struct netif *netif);
static err_t    low_level_output(struct netif *netif, struct pbuf *p);
static struct pbuf *low_level_input(void);
static void     eth_rx_task(void *argument);

static int32_t  phy_read(uint16_t reg, uint32_t *value);
static int32_t  phy_write(uint16_t reg, uint16_t value);
static void     phy_start_autoneg(void);
static int32_t  phy_get_link_state(uint32_t *speed, uint32_t *duplex);

/* ------------------------------------------------------------------ */
/* 诊断接口                                                            */
/* ------------------------------------------------------------------ */

const amr_eth_stats_t *amr_ethernetif_stats(void)
{
    return &s_stats;
}

/* ------------------------------------------------------------------ */
/* 开机自检：确认 DMA 缓冲落在 DMA 可达的 SRAM 里                        */
/*                                                                     */
/* 为什么值得写这段：CCM（0x10000000）只连 CPU 的总线，DMA 完全访问不到。*/
/* 把以太网缓冲放错地方的症状是"链路能协商成功但一个包也收不到"，        */
/* 不报错、不崩溃，极难定位。这里在初始化时直接判定并报出来。            */
/* ------------------------------------------------------------------ */

static bool ram_is_dma_reachable(const void *ptr, size_t len)
{
    uintptr_t start = (uintptr_t)ptr;
    uintptr_t end   = start + (uintptr_t)len;

    if (start >= AMR_CCM_BASE && start < (AMR_CCM_BASE + (64UL * 1024UL))) {
        return false;
    }
    return (start >= AMR_SRAM_BASE) && (end <= (AMR_SRAM_BASE + AMR_SRAM_SIZE));
}

static bool dma_buffers_are_reachable(void)
{
    return ram_is_dma_reachable(s_rx_desc, sizeof(s_rx_desc))
        && ram_is_dma_reachable(s_tx_desc, sizeof(s_tx_desc))
        && ram_is_dma_reachable(s_rx_buf, sizeof(s_rx_buf))
        && ram_is_dma_reachable(s_tx_buf, sizeof(s_tx_buf));
}

/* ------------------------------------------------------------------ */
/* RX：DMA 缓冲供给与"拷进 pbuf"                                       */
/* ------------------------------------------------------------------ */

/**
 * @brief HAL 索取一块 DMA 可写缓冲（强定义覆盖 HAL 的弱符号）。
 *
 * 按轮转发号，不做空闲链表：配合 AMR_ETH_RX_BUF_CNT = 2×描述符数，
 * 可以保证一轮补装不会把仍被持有的缓冲重复发出去（理由见文件头注释）。
 *
 * ⚠️ 调用上下文：只在 HAL_ETH_ReadData / 描述符补装时被调用，即任务上下文。
 *    本项目中 ETH 中断不触碰这里，因此 s_rx_buf_idx 无需原子保护。
 */
void HAL_ETH_RxAllocateCallback(uint8_t **buff)
{
    *buff = &s_rx_buf[s_rx_buf_idx][0];

    s_rx_buf_idx++;
    if (s_rx_buf_idx >= AMR_ETH_RX_BUF_CNT) {
        s_rx_buf_idx = 0U;
    }
}

/**
 * @brief HAL 通知"这段缓冲已收满 Length 字节"，在此把它拷进 pbuf 并挂链。
 *
 * 拷贝而不是接管缓冲，是本文件与 ST 官方 ethernetif.c 的核心差异。
 */
void HAL_ETH_RxLinkCallback(void **pStart, void **pEnd,
                           uint8_t *buff, uint16_t Length)
{
    struct pbuf *p;

    if (buff == NULL || Length == 0U) {
        return;
    }

    /* PBUF_POOL 会自动按 PBUF_POOL_BUFSIZE 拼出足够容纳 Length 的链 */
    p = pbuf_alloc(PBUF_RAW, Length, PBUF_POOL);
    if (p == NULL) {
        s_stats.rx_pbuf_fail++;
        return;   /* 丢这一帧，但不能影响 DMA 继续收 */
    }

    /* ⚠️ 必须用 pbuf_take 而不是 memcpy(p->payload, ...)：
       当 Length 大于单个 PBUF_POOL_BUFSIZE 时 pbuf 是多块链，
       直接 memcpy 只会填满第一块，后面的数据全丢且长度撒谎。
       本板 PBUF_POOL_BUFSIZE = 512、单帧可达 1518，这条一定会走到。 */
    if (pbuf_take(p, buff, Length) != ERR_OK) {
        pbuf_free(p);
        s_stats.rx_pbuf_fail++;
        return;
    }

    if (*pStart == NULL) {
        *pStart = p;
    } else {
        /* 追加到链尾，并把本段长度补进前面所有块的 tot_len。
           正常配置下（接收缓冲 1536 > 最大帧长）一帧只落一个缓冲，
           循环只走一次；这里保留完整处理以防将来调小缓冲长度。 */
        struct pbuf *q;
        for (q = (struct pbuf *)(*pStart); q != NULL; q = q->next) {
            q->tot_len = (u16_t)(q->tot_len + Length);
        }
        ((struct pbuf *)(*pEnd))->next = p;
    }
    *pEnd = p;
}

static struct pbuf *low_level_input(void)
{
    struct pbuf *p = NULL;

    if (HAL_ETH_ReadData(&s_eth, (void **)&p) != HAL_OK) {
        s_stats.rx_link_errors++;
        return NULL;
    }

    if (p != NULL) {
        s_stats.rx_frames++;
    }
    return p;
}

/**
 * @brief 把当前已到达的帧全部交给 LwIP。
 *
 * 循环取值直到读空：一次中断可能对应多个已到帧，逐一处理能少几次任务切换。
 */
static void ethernetif_input_loop(struct netif *netif)
{
    struct pbuf *p;

    do {
        p = low_level_input();
        if (p != NULL) {
            if (netif->input(p, netif) != ERR_OK) {
                /* tcpip 邮箱满或上层拒绝：由我们释放 */
                pbuf_free(p);
            }
        }
    } while (p != NULL);
}

/* ------------------------------------------------------------------ */
/* RX 任务                                                             */
/* ------------------------------------------------------------------ */

static void eth_rx_task(void *argument)
{
    struct netif *netif = (struct netif *)argument;

    for (;;) {
        if (xSemaphoreTake(s_rx_sem, portMAX_DELAY) == pdTRUE) {
            ethernetif_input_loop(netif);
        }
    }
}

/* ------------------------------------------------------------------ */
/* 中断                                                                */
/*                                                                     */
/* ETH_IRQHandler 在这里定义（启动文件的向量表由弱符号指向它）。        */
/* 注意：本文件是唯一允许出现外设中断处理的地方 —— stm32f4xx_it.c 保持  */
/* 只放内核异常，便于审查。                                            */
/* ------------------------------------------------------------------ */

void ETH_IRQHandler(void)
{
    HAL_ETH_IRQHandler(&s_eth);
}

/**
 * @brief 接收完成回调（中断上下文）。
 *
 * 只做一件事：唤醒接收任务。**不调用任何 LwIP 接口**。
 */
void HAL_ETH_RxCpltCallback(ETH_HandleTypeDef *heth)
{
    BaseType_t higher_prio_woken = pdFALSE;

    (void)heth;
    (void)xSemaphoreGiveFromISR(s_rx_sem, &higher_prio_woken);
    portYIELD_FROM_ISR(higher_prio_woken);
}

/**
 * @brief 发送完成回调（中断上下文）。
 *
 * HAL_ETH_Transmit 是阻塞式等待 OWN 位，正常路径下不需要在这里做任何事。
 */
void HAL_ETH_TxCpltCallback(ETH_HandleTypeDef *heth)
{
    (void)heth;
}

/**
 * @brief 错误回调（中断上下文）。
 *
 * 只累计计数并唤醒接收任务去处理（DMA 出错后往往需要读走残留描述符
 * 才能恢复）。恢复动作一律放在任务里做，ISR 不碰硬件状态机。
 */
void HAL_ETH_ErrorCallback(ETH_HandleTypeDef *heth)
{
    BaseType_t higher_prio_woken = pdFALSE;

    s_stats.dma_errors++;
    /* HAL has already W1C-cleared IRQ flags: preserve its latched cause before
     * clearing the handle. DMASR alone here would lose the actual IRQ cause. */
    const uint32_t error=heth->ErrorCode, dma=heth->DMAErrorCode;
    s_stats.last_hal_error=error;s_stats.last_dma_error=dma;
    s_stats.last_dma_status=heth->Instance->DMASR;
    s_stats.last_error_ms=HAL_GetTick();
    s_stats.hal_error_or|=error;s_stats.dma_error_or|=dma;
    if(dma&ETH_DMASR_RBUS){++s_stats.rx_buffer_unavailable;}
    if(dma&ETH_DMASR_RWTS){++s_stats.rx_watchdog;}
    if(dma&ETH_DMASR_ETS){++s_stats.tx_early;}
    if(dma&ETH_DMASR_FBES){++s_stats.fatal_bus_errors;}
    if(dma&ETH_DMASR_RPSS){++s_stats.rx_process_stopped;}
    if(dma&ETH_DMASR_TPSS){++s_stats.tx_process_stopped;}
    if(!(dma&(ETH_DMASR_RBUS|ETH_DMASR_RWTS|ETH_DMASR_ETS|ETH_DMASR_FBES|
              ETH_DMASR_RPSS|ETH_DMASR_TPSS))){++s_stats.dma_other;}
    s_eth.ErrorCode    = 0U;   /* 清掉，避免 HAL 状态机卡在错误态 */
    s_eth.DMAErrorCode = 0U;

    (void)xSemaphoreGiveFromISR(s_rx_sem, &higher_prio_woken);
    portYIELD_FROM_ISR(higher_prio_woken);

    (void)heth;
}

/* ------------------------------------------------------------------ */
/* PHY（LAN8720A）                                                     */
/*                                                                     */
/* 直接操作 MDIO，不依赖厂商 BSP —— 链路管理是本驱动的职责，            */
/* 交给外部文件反而让"谁能改 MAC 配置"变得模糊。                       */
/* ------------------------------------------------------------------ */

static int32_t phy_read(uint16_t reg, uint32_t *value)
{
    return (HAL_ETH_ReadPHYRegister(&s_eth, AMR_ETH_PHY_ADDR, reg, value) == HAL_OK)
           ? 0 : -1;
}

static int32_t phy_write(uint16_t reg, uint16_t value)
{
    return (HAL_ETH_WritePHYRegister(&s_eth, AMR_ETH_PHY_ADDR, reg,
                                     (uint32_t)value) == HAL_OK)
           ? 0 : -1;
}

/** @brief 启动 PHY 自协商。 */
static void phy_start_autoneg(void)
{
    uint32_t bcr = 0U;

    if (phy_read(LAN8720A_BCR, &bcr) != 0) {
        return;
    }

    bcr &= ~(PHY_BCR_POWER_DOWN | PHY_BCR_ISOLATE | PHY_BCR_ANRESTART);
    bcr |= PHY_BCR_ANEGO;
    (void)phy_write(LAN8720A_BCR, (uint16_t)bcr);

    /* 重启自协商，让 PHY 重新探测对端能力 */
    bcr |= PHY_BCR_ANRESTART;
    (void)phy_write(LAN8720A_BCR, (uint16_t)bcr);
}

/**
 * @brief 读链路状态。
 * @return 0 链路断开；1 已连接（速率与双工由调用方从 speed / duplex 指针取）。
 */
static int32_t phy_get_link_state(uint32_t *speed, uint32_t *duplex)
{
    uint32_t bsr = 0U;
    uint32_t scsr = 0U;

    if (phy_read(LAN8720A_BSR, &bsr) != 0) {
        return 0;
    }
    if ((bsr & 0x0004U) == 0U) {   /* BSR bit2 = Link Status */
        return 0;
    }

    if (phy_read(LAN8720A_PHYSCSR, &scsr) != 0) {
        return 0;
    }
    if ((scsr & PHYSCSR_ANEGO_DONE) == 0U) {
        /* 链路已通但自协商未完成：暂时按 100M 全双工放行，
           否则会一直等不到 "完成" 而永久不通。 */
        *speed  = ETH_SPEED_100M;
        *duplex = ETH_FULLDUPLEX_MODE;
        return 1;
    }

    switch (scsr & PHYSCSR_SPEED_MASK) {
        case PHYSCSR_100BTX_FD:
            *speed = ETH_SPEED_100M;  *duplex = ETH_FULLDUPLEX_MODE;  break;
        case PHYSCSR_100BTX_HD:
            *speed = ETH_SPEED_100M;  *duplex = ETH_HALFDUPLEX_MODE; break;
        case PHYSCSR_10BT_FD:
            *speed = ETH_SPEED_10M;   *duplex = ETH_FULLDUPLEX_MODE;  break;
        case PHYSCSR_10BT_HD:
            *speed = ETH_SPEED_10M;   *duplex = ETH_HALFDUPLEX_MODE;  break;
        default:
            *speed  = ETH_SPEED_100M;
            *duplex = ETH_FULLDUPLEX_MODE;
            break;
    }
    return 1;
}

/**
 * @brief 周期调用：根据 PHY 状态更新 MAC 与 netif。
 *
 * MDIO 是慢速总线，一次读要几十微秒，因此放在任务里轮询（1 Hz 足够），
 * 不放中断。
 */
void amr_ethernet_link_check(struct netif *netif)
{
    ETH_MACConfigTypeDef mac_cfg = {0};
    uint32_t speed = 0U;
    uint32_t duplex = 0U;
    int32_t  up = phy_get_link_state(&speed, &duplex);

    if (up && !netif_is_link_up(netif)) {
        if (HAL_ETH_GetMACConfig(&s_eth, &mac_cfg) != HAL_OK) {
            return;
        }
        mac_cfg.Speed      = speed;
        mac_cfg.DuplexMode = duplex;
        (void)HAL_ETH_SetMACConfig(&s_eth, &mac_cfg);

        netif_set_link_up(netif);
        netif_set_up(netif);
    } else if (!up && netif_is_link_up(netif)) {
        /* 先停上层，避免在链路已断时继续往外发 */
        netif_set_down(netif);
        netif_set_link_down(netif);
    } else {
        /* 状态未变，无需动作 */
    }
}

/* ------------------------------------------------------------------ */
/* 发送                                                                */
/* ------------------------------------------------------------------ */

static err_t low_level_output(struct netif *netif, struct pbuf *p)
{
    ETH_BufferTypeDef tx_buffer;
    HAL_StatusTypeDef st;
    uint32_t total = p->tot_len;

    (void)netif;

    if (total == 0U) {
        return ERR_OK;
    }
    if (total > AMR_ETH_TX_BUF_LEN) {
        s_stats.tx_too_long++;
        return ERR_MEM;
    }

    /* 压成一段连续缓冲：既让 DMA 只处理一个描述符（完成判定精确），
       也避免把 LwIP 的 pbuf 内存交给 DMA 长期持有。 */
    if (pbuf_copy_partial(p, s_tx_buf, (u16_t)total, 0) != (u16_t)total) {
        return ERR_IF;
    }

    tx_buffer.buffer = s_tx_buf;
    tx_buffer.len    = total;
    tx_buffer.next   = NULL;

    s_tx_cfg.Length   = total;
    s_tx_cfg.TxBuffer = &tx_buffer;

    st = HAL_ETH_Transmit(&s_eth, &s_tx_cfg, AMR_ETH_TX_TIMEOUT_MS);
    if (st != HAL_OK) {
        if ((s_eth.ErrorCode & HAL_ETH_ERROR_TIMEOUT) != 0U) {
            s_stats.tx_timeout++;
        } else {
            s_stats.tx_busy++;
        }
        s_eth.ErrorCode = 0U;
        return ERR_IF;
    }

    s_stats.tx_frames++;
    return ERR_OK;
}

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */

static void low_level_init(struct netif *netif)
{
    /* MAC 地址：本地管理位置一，避免与真实厂商前缀冲突。
       正式出厂前应从参数区读取，见 storage_service。 */
    static uint8_t mac[6] = {0x02U, 0x00U, 0x00U, 0x00U, 0x00U, 0x01U};

    /* ---- 开机自检：DMA 缓冲必须可达 ---- */
    if (!dma_buffers_are_reachable()) {
        /* 走到这里说明有人把 DMA 缓冲放进了 CCM。
           直接判定失败比让它"看起来正常但一个包都收不到"要好得多。 */
        netif->flags &= (u8_t)~NETIF_FLAG_LINK_UP;
        return;
    }

    s_eth.Instance                 = ETH;
    s_eth.Init.MACAddr             = mac;
    s_eth.Init.MediaInterface      = HAL_ETH_RMII_MODE;
    s_eth.Init.TxDesc              = s_tx_desc;
    s_eth.Init.RxDesc              = s_rx_desc;
    s_eth.Init.RxBuffLen           = AMR_ETH_RX_BUF_LEN;

    if (HAL_ETH_Init(&s_eth) != HAL_OK) {
        return;
    }

    /* 发送侧配置：硬件算校验和、硬件插 CRC/填充。
       注意这里不设 TxConfig.pData —— pData 是给"零拷贝发送"用的
       （让 HAL 发完后回调释放 pbuf），我们压成了自有的静态缓冲，
       不需要也不应该让 HAL 去释放任何 pbuf。 */
    (void)memset(&s_tx_cfg, 0, sizeof(s_tx_cfg));
    s_tx_cfg.Attributes   = ETH_TX_PACKETS_FEATURES_CSUM | ETH_TX_PACKETS_FEATURES_CRCPAD;
    s_tx_cfg.ChecksumCtrl = ETH_CHECKSUM_IPHDR_PAYLOAD_INSERT_PHDR_CALC;
    s_tx_cfg.CRCPadCtrl   = ETH_CRC_PAD_INSERT;
    s_tx_cfg.pData        = NULL;

    /* ---- netif 公共字段 ---- */
    netif->hwaddr_len = ETH_HWADDR_LEN;
    (void)memcpy(netif->hwaddr, mac, ETH_HWADDR_LEN);
    netif->mtu = (u16_t)AMR_ETH_MTU;

    netif->flags |= NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP;

    /* ---- PHY 起来并开始自协商 ---- */
    phy_start_autoneg();

    /* ---- 打开接收中断 ---- */
    if (HAL_ETH_Start_IT(&s_eth) != HAL_OK) {
        return;
    }

    /* 链路最终状态由 amr_ethernet_link_check() 周期更新；
       自协商需要时间，这里不急着置 link up。 */
}

err_t amr_ethernetif_init(struct netif *netif)
{
    LWIP_ASSERT("netif != NULL", netif != NULL);

    netif->name[0] = AMR_IFNAME0;
    netif->name[1] = AMR_IFNAME1;

    netif->output     = etharp_output;
    netif->linkoutput = low_level_output;

    low_level_init(netif);

    return ERR_OK;
}

amr_rc_t amr_ethernetif_platform_init(void)
{
    if (!dma_buffers_are_reachable()) {
        return AMR_ERR_FAULT;
    }

    /* 静态创建：11.1 要求 FreeRTOS 对象优先静态创建 */
    s_rx_sem = xSemaphoreCreateBinaryStatic(&s_rx_sem_buf);
    if (s_rx_sem == NULL) {
        return AMR_ERR_IO;
    }

    return AMR_OK;
}

/**
 * @brief 创建接收任务。
 *
 * 与 platform_init 分开，是因为任务要绑定具体的 netif，而 netif 是
 * LwIP 初始化阶段（tcpip_init + netif_add）之后才存在的。
 *
 * 优先级取 TCPIP 线程同档（3）：接收任务只做"取帧 + 投递"，
 * 真正的协议处理在 tcpip 线程里。高于它没有收益，低于它会让
 * DMA 环得不到及时排空。
 */
amr_rc_t amr_ethernetif_start(struct netif *netif)
{
    TaskHandle_t h;

    if (netif == NULL || s_rx_sem == NULL) {
        return AMR_ERR_PARAM;
    }

    h = xTaskCreateStatic(eth_rx_task,
                          "eth_rx",
                          (uint32_t)(sizeof(s_rx_task_stack) / sizeof(StackType_t)),
                          netif,
                          3U,
                          s_rx_task_stack,
                          &s_rx_task_tcb);
    if (h == NULL) {
        return AMR_ERR_IO;
    }

    return AMR_OK;
}
