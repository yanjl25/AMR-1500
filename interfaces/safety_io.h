/**
 * @file    safety_io.h
 * @brief   安全 IO 的**硬件边界契约**：DI 通道与 DO 通道。
 *
 * 分层：interfaces/（L0）。目标是**目标端专属**，实现在
 *       drivers/safety_io/safety_io.c；主机单测不编译它。
 *
 * ===========================================================================
 * 这里只做"读电平 / 写电平"，不做任何判断
 * ===========================================================================
 *
 * 极性归一化、消抖、映射到逻辑安全信号，全部在 services/safety/
 * safety_channel.c 里做 —— 那是纯逻辑，能在 PC 上单测。
 *
 * 本模块**只负责**：
 *   · 把 8 路 DI 的 MCU 侧原始电平读成一个字节
 *   · 把 8 路 DO 写出去
 *
 * 引脚定义、极性、阈值一律不在这里 —— 引脚表见 docs/pin-map.md。
 *
 * ===========================================================================
 * ⚠️ 唯一一处硬件常识必须写在这里：DO 是正逻辑
 * ===========================================================================
 *
 * 板载 DO 是光耦隔离低边 N-MOS：**MCU 高 → 光耦导通 → MOS 导通 → 负载得电**。
 * 继电器/负载接法是 `VDD → 负载 → OUTn`（见 pin-map.md 第 2 节），
 * 因此**不需要外部反相**，固件也不做任何补偿。
 */
#ifndef AMR_SAFETY_IO_H
#define AMR_SAFETY_IO_H

#include "amr_types.h"

/* ------------------------------------------------------------------ */
/* 通道                                                                */
/*                                                                     */
/* 顺序即位序：raw_bits 的第 n 位对应 DI 通道 n；mask 的第 n 位对应      */
/* DO 通道 n。枚举值必须连续，且 COUNT 最后。                            */
/* ------------------------------------------------------------------ */

/** DI 通道（对应板上 INxx 与 MCU 的 PG0~PG7）。 */
typedef enum {
    AMR_DI_IN00 = 0,   /**< PG0 */
    AMR_DI_IN01,       /**< PG1 */
    AMR_DI_IN02,       /**< PG2 */
    AMR_DI_IN03,       /**< PG3 */
    AMR_DI_IN10,       /**< PG4 */
    AMR_DI_IN11,       /**< PG5 */
    AMR_DI_IN12,       /**< PG6 */
    AMR_DI_IN13,       /**< PG7 */
    AMR_DI_COUNT
} amr_di_ch_t;

/** DO 通道（对应板上 OUT00~OUT07）。 */
typedef enum {
    AMR_DO_OUT00 = 0,  /**< PF8 */
    AMR_DO_OUT01,      /**< PF5 */
    AMR_DO_OUT02,      /**< PF4 */
    AMR_DO_OUT03,      /**< PF3 */
    AMR_DO_OUT04,      /**< PF2 */
    AMR_DO_OUT05,      /**< PE4 */
    AMR_DO_OUT06,      /**< PE3 */
    AMR_DO_OUT07,      /**< PE2 —— 充电允许继电器 */
    AMR_DO_COUNT
} amr_do_ch_t;

/**
 * @brief **BMS 保持回路继电器**（电池「远程开关」，`GX16-8` Pin 3）。
 *
 * 用别名而不是新增枚举值：通道号不变，只是给 `OUT00` 一个语义名，
 * 免得代码里出现裸的 `AMR_DO_OUT00` 看不出它是干什么的。
 *
 * 2026-10-26改为COM-NC：OUT00关闭时保持供电，开启时断开保持。
 * 上电/运行/复位期间不得为"保电"而开启该输出。详见app/bms_hold.h。
 */
#define AMR_DO_BMS_HOLD   AMR_DO_OUT00

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */

/**
 * @brief 初始化 GPIO。
 *
 * 顺序上必须先做这件事，且**在配置成输出的同一刻就把电平写低**：
 * 上电到此处之间引脚是高阻的，不能让它有机会驱动出高电平。
 * 配置后：DI = 输入 + 上拉（与板上 4.7K 外部上拉并联）；
 *         DO = 推挽输出，初始全部关断。
 *
 * @return AMR_OK
 */
amr_rc_t amr_safety_io_init(void);

/**
 * @brief 一次性读回 8 路 DI 的 **MCU 侧原始电平**。
 *
 * @param raw_bits 输出：bit n = DI 通道 n 的 MCU 引脚电平（1 = 高）。
 *                 注意这是**电气电平**，不是"有信号" —— 极性由上层归一化。
 * @return AMR_OK / AMR_ERR_PARAM
 */
amr_rc_t amr_safety_io_read(uint8_t *raw_bits);

/** MCU GPIO输出锁存寄存器回读；不代表继电器/负载已动作，不修改输出。 */
amr_rc_t amr_safety_io_read_outputs(uint16_t *bits);

/**
 * @brief 写单路 DO。
 *
 * @param on true = 负载得电（MCU 引脚输出高）
 * @return AMR_OK / AMR_ERR_PARAM（通道越界）
 */
amr_rc_t amr_safety_io_write(amr_do_ch_t ch, bool on);

/**
 * @brief 一次性写全部 DO（bit n = 通道 n）。
 * @return AMR_OK / AMR_ERR_PARAM
 */
amr_rc_t amr_safety_io_write_all(uint16_t mask);

#endif /* AMR_SAFETY_IO_H */
