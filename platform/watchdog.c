/**
 * @file    watchdog.c
 * @brief   IWDG 硬件驱动与复位原因读取。
 *
 * 为什么用 IWDG 而不是 WWDG：
 *   IWDG 由**独立的 LSI 振荡器**驱动，与主时钟、PLL、HSE 完全无关。
 *   主时钟跑飞、HSE 停振这类故障下 IWDG 仍然有效，而 WWDG 挂在 APB1 上，
 *   恰恰依赖我们可能已经失去的那部分系统。安全机制不应该和它要保护的
 *   对象共享失效模式。
 *
 * 代价是 LSI 精度差（标称 32 kHz，容差可达 ±50%），所以超时时间不能贴着
 * 需求取值 —— 见 amr_watchdog_hw_init 的注释。
 */
#include "watchdog.h"
#include "watchdog_if.h"

#include "stm32f4xx_hal.h"

/* ------------------------------------------------------------------ */
/* IWDG 句柄与配置                                                     */
/* ------------------------------------------------------------------ */

static IWDG_HandleTypeDef s_iwdg;

/** 复位原因的锁存值（首次调用时填充，见头文件说明）。 */
static uint32_t s_reset_cause;
static bool     s_reset_cause_latched;

/**
 * @brief IWDG 的时钟源准备。
 *
 * HAL 不会替我们使能 LSI，需要在这里做。还要等 LSIRDY ——
 * 不等就配预分频的话，IWDG 可能在 LSI 尚未稳定时就开始计数，
 * 实际超时时间会比预期短很多。
 */
void HAL_IWDG_MspInit(IWDG_HandleTypeDef *hiwdg)
{
    (void)hiwdg;

    __HAL_RCC_LSI_ENABLE();

    /* LSI 起振典型 40 us，给到 10 ms 上限足够宽松 */
    {
        uint32_t wait = 10000u;
        while ((__HAL_RCC_GET_FLAG(RCC_FLAG_LSIRDY) == 0U) && (wait > 0u)) {
            wait--;
        }
    }
}

/* ------------------------------------------------------------------ */
/* 启动与喂狗                                                          */
/* ------------------------------------------------------------------ */

amr_rc_t amr_watchdog_hw_init(uint32_t timeout_ms)
{
    uint32_t reload;

    /* ------------------------------------------------------------------
     * 超时时间换算 —— 这里**曾经算错 4 倍**，记录清楚避免重犯。
     *
     *   IWDG 的计数时钟 = LSI / 预分频
     *                   = 32 kHz / 32（IWDG_PRESCALER_32）
     *                   = 1 kHz          -> **1 个计数 = 1 ms**
     *
     *   超时 = (RLR + 1) / 计数时钟 = (RLR + 1) ms
     *
     *   所以 reload 直接等于"毫秒数减一"，**不是 timeout_ms / 4**。
     *   原先写成 /4，本意是 2 s 的看门狗实际只有 501 ms —— 后果是启动
     *   阶段任何停滞都会在 0.5 s 内触发复位，表现为高频复位循环，
     *   而且会与诊断采样的周期发生"相位锁定"，把问题伪装成别的东西。
     *
     *   RLR 是 12 位，上限 4095 -> 预分频 32 下最长约 4.1 s。
     *   需要更长就换更大的预分频（每档 ×2）。
     * ------------------------------------------------------------------ */
    reload = (timeout_ms == 0u) ? 1u : (timeout_ms - 1u);
    if (reload > 0xFFFu) {
        reload = 0xFFFu;
    }

    /* F4 的 IWDG 没有窗口特性（Window 是 F7/H7/L4 才有的），
       因此 IWDG_InitTypeDef 只有 Prescaler 与 Reload 两个成员。
       窗口看门狗在 F4 上由独立的 WWDG 外设提供，本项目不用（理由见文件头）。 */
    s_iwdg.Instance       = IWDG;
    s_iwdg.Init.Prescaler = IWDG_PRESCALER_32;
    s_iwdg.Init.Reload    = reload;

    if (HAL_IWDG_Init(&s_iwdg) != HAL_OK) {
        return AMR_ERR_IO;
    }

    return AMR_OK;
}

void amr_watchdog_hw_feed(void)
{
    /* ⚠️ 这里**不能**通过检查返回值来决定重试或补救。
       喂狗失败（HAL_ERROR）说明 IWDG 已经因为被暂停/停止而失去保护能力，
       是一个必须让系统停下来的状态。用 (void) 显式表示"我们接受它，
       但绝不忽略它"—— 该判定逻辑放在看门狗服务里（二级监督）。 */
    (void)HAL_IWDG_Refresh(&s_iwdg);
}

/* ------------------------------------------------------------------ */
/* 复位原因                                                            */
/* ------------------------------------------------------------------ */

uint32_t amr_watchdog_reset_cause(void)
{
    uint32_t csr;
    uint32_t cause = 0u;

    if (s_reset_cause_latched) {
        return s_reset_cause;
    }

    csr = RCC->CSR;

    if ((csr & RCC_CSR_PORRSTF)  != 0u) { cause |= AMR_RESET_POR;      }
    if ((csr & RCC_CSR_PINRSTF)  != 0u) { cause |= AMR_RESET_PIN;      }
    if ((csr & RCC_CSR_BORRSTF)  != 0u) { cause |= AMR_RESET_BOR;      }
    if ((csr & RCC_CSR_SFTRSTF)  != 0u) { cause |= AMR_RESET_SOFTWARE; }
    if ((csr & RCC_CSR_IWDGRSTF) != 0u) { cause |= AMR_RESET_IWDG;     }
    if ((csr & RCC_CSR_WWDGRSTF) != 0u) { cause |= AMR_RESET_WWDG;     }
    if ((csr & RCC_CSR_LPWRRSTF) != 0u) { cause |= AMR_RESET_LOWPOWER; }

    /* 写 RMVF 清除全部标志位，保证下一次启动读到的是它自己的原因。
       不清的话，一次上电复位会把 PORRSTF 一直留在寄存器里，
       之后每次看门狗复位都会同时报出 POR —— 现场分析会被误导。 */
    __HAL_RCC_CLEAR_RESET_FLAGS();

    s_reset_cause         = cause;
    s_reset_cause_latched = true;

    return cause;
}
