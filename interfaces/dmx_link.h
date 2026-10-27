/**
 * @file    dmx_link.h
 * @brief   L2 灯带物理层 —— USART3 @250kbps/8N2 + Break/MAB 波形（**只目标端**）。
 *
 * 与 dmx_device 的分工：
 *   `dmx_device` 决定"这一帧该是什么字节"（纯逻辑，可 PC 单测）；
 *   `dmx_link`  负责"怎么把它变成 PB10 上的电平"（碰 HAL，目标端独有）。
 *
 * ── 为什么 Break 必须在这里、用 GPIO 手工生成 ──────────────────────────────
 *  DMX512 的 Break 是"总线上持续 92µs 的低电平"，**不是数据字节**
 *  （docs/灯带/DMX512协议发送与接收.doc 明确：break = 92µs 低、
 *   mark after break = 12µs 高）。
 *  · 走以太网/串口服务器**不可能**做到 —— 字节级透传会把它破坏掉，
 *    这条链路因此只能用板载 SP485 直发（DEVELOPMENT_GUIDE 4 章）。
 *  · STM32 USART 的 `SBK` 位也不行 —— 它只发一个"帧长"低电平，
 *    8N2 下 11 bit = 44µs，**不到 92µs**（发两次 88µs 仍不标准）。
 *  ⇒ 因此把 PB10 临时切成 GPIO 推挽输出，用 DWT 周期计数器定时拉低/拉高。
 *
 * ── 电气 ──────────────────────────────────────────────────────────────────
 *  整机原理图 p12：J1.15(A，PB10/U3_TX) J1.16(B)，A3/B3 并联到 -U5~-U8 四条灯带。
 *  DEVELOPMENT_GUIDE 4 章：DMX 只发不收，**DE 固定使能即可，不需要方向切换**。
 */
#ifndef AMR_DMX_LINK_H
#define AMR_DMX_LINK_H

#include "amr_types.h"

/** @brief 初始化 USART3 + DE + DWT 周期计数器。调用一次。 */
amr_rc_t amr_dmx_link_init(void);

/**
 * @brief 发送一帧（自动补 Break 92µs + MAB 12µs）。
 *
 * 阻塞式：33 字节 @ 8N2/250kbps ≈ 1.45 ms（DmxTask 20 ms 周期 ⇒ 占 7% CPU）。
 * 若将来要把帧发满 512 字节（22.6 ms），**必须先改成 DMA**，否则会顶住周期。
 *
 * @param frame 至少含 Start Code
 * @param len   字节数
 * @return AMR_OK / AMR_ERR_PARAM / AMR_ERR_NOT_READY（未 init）/ AMR_ERR_BUSY（上一帧未完）
 */
amr_rc_t amr_dmx_link_send(const uint8_t *frame, unsigned len);

/** @brief 诊断：已成功发送的帧数。 */
uint32_t amr_dmx_link_frames(void);

/** @brief 诊断：发送失败次数（HAL 报错或参数非法）。 */
uint32_t amr_dmx_link_errors(void);
/** 最近一次HAL发送失败：1=ERROR/2=BUSY/3=TIMEOUT；0表示尚无HAL失败。 */
uint32_t amr_dmx_link_last_hal_error(void);
uint32_t amr_dmx_link_last_error_ms(void);

/** @brief 诊断：DE 引脚当前电平（1 = 发送态）。用于确认极性接反没接反。 */
bool amr_dmx_link_de_state(void);

#endif /* AMR_DMX_LINK_H */
