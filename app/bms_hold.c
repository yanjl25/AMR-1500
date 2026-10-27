/**
 * @file    bms_hold.c
 * @brief   BMS 保持回路的实现（**只在目标端编译**）。
 *
 * 常闭接线：OUT00关闭保持供电，OUT00开启请求断电。
 */
#include "bms_hold.h"

#include "stm32f4xx_hal.h"
#include "safety_io.h"

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

static bool     s_hold_enabled;

/** 确认进入供电保持状态的时刻；不是继电器线圈吸合时刻。 */
static uint32_t s_hold_since_ms;

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */

amr_rc_t amr_bms_hold_engage(void)
{
    amr_rc_t rc;

    if (s_hold_enabled) {
        return AMR_OK;      /* 幂等：重复调用不重新计时 */
    }

    /* 只管理本通道，不重新初始化其他DO。COM-NC接线下，线圈失电
       才是保持供电；复位/OTA期间的默认关断态同样保持触点闭合。 */
    rc = amr_safety_io_write(AMR_DO_BMS_HOLD, false);
    if (rc != AMR_OK) {
        return rc;
    }

    s_hold_since_ms = HAL_GetTick();
    s_hold_enabled = true;

    return AMR_OK;
}

amr_rc_t amr_bms_hold_release(void)
{
    amr_rc_t rc;

    /* 请求关机：线圈得电，COM-NC断开。 */
    rc = amr_safety_io_write(AMR_DO_BMS_HOLD, true);
    if (rc == AMR_OK) {
        s_hold_enabled = false;
    }

    return rc;
}

bool amr_bms_hold_is_engaged(void)
{
    return s_hold_enabled;
}

uint32_t amr_bms_hold_delay_ms(void)
{
    /* 保留诊断API；表示软件确认保持的时刻，不再是2秒内吸合的预算。 */
    return s_hold_enabled ? s_hold_since_ms : UINT32_MAX;
}
