/**
 * @file    bms_hold.c
 * @brief   BMS 保持回路的实现（**只在目标端编译**）。
 *
 * 背景、失效安全原理与两条硬约束见 app/bms_hold.h。
 */
#include "bms_hold.h"

#include "stm32f4xx_hal.h"
#include "safety_io.h"

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

static bool     s_engaged;

/** 吸合发生的时刻（`HAL_GetTick()`，自 TIM7 时基建立起算）。 */
static uint32_t s_engage_ms;

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */

amr_rc_t amr_bms_hold_engage(void)
{
    amr_rc_t rc;

    if (s_engaged) {
        return AMR_OK;      /* 幂等：重复调用不重新计时 */
    }

    /* ⚠️ 刻意**不**在这里调 amr_safety_io_init()：
       它的语义是"DO 初始全部关断"，再调一次会把刚吸合的保持回路放开。
       调用方（main）必须已经初始化过。见 bms_hold.h 的约束 2。 */
    rc = amr_safety_io_write(AMR_DO_BMS_HOLD, true);
    if (rc != AMR_OK) {
        return rc;
    }

    /* 先记时刻再置标志：反过来会让诊断行短暂看到"已吸合但耗时 0ms"。 */
    s_engage_ms = HAL_GetTick();
    s_engaged   = true;

    return AMR_OK;
}

amr_rc_t amr_bms_hold_release(void)
{
    amr_rc_t rc;

    rc = amr_safety_io_write(AMR_DO_BMS_HOLD, false);
    if (rc == AMR_OK) {
        s_engaged = false;
    }

    return rc;
}

bool amr_bms_hold_is_engaged(void)
{
    return s_engaged;
}

uint32_t amr_bms_hold_delay_ms(void)
{
    /* ⚠️ 未吸合时返回 UINT32_MAX，**不是 0**：
       "吸合耗时 0ms" 是**正常且最好**的结果（吸合发生在上电最早期），
       必须与"根本没吸合"区分开。诊断行会打出 4294967295，极其显眼。
       首版返回 0，于是 bms=0 看着像正常 —— 实际分不清是"很快"还是"没吸合"。 */
    return s_engaged ? s_engage_ms : UINT32_MAX;
}
