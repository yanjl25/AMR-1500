/**
 * @file    shutdown.c
 * @brief   长按关机检测与BMS断开保持请求（只在目标端编译）。
 *
 * 背景、三个边界见 app/shutdown.h。
 */
#include "shutdown.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>

#include "bms_hold.h"
#include "log_service.h"

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

static bool     s_executed;
static bool     s_tracking;        /**< 是否正在计一按 */
static uint32_t s_press_start_ms;  /**< 本按的开始时刻     */
static uint32_t s_held_ms;         /**< 本按已持续多久     */

/* ------------------------------------------------------------------ */
/* 执行下电                                                            */
/* ------------------------------------------------------------------ */

/**
 * @brief 请求下电：开启OUT00使常闭触点断开，实际掉电时序由BMS决定。
 *
 * 这里就是收尾点：能做的都在这儿做完，再断回路。
 * 将来若接入 storage_service（落盘日志 / 参数），也应加在这一段之前。
 */
static void shutdown_execute(uint32_t held_ms)
{
    /* 先打日志再断回路 —— 顺序不能反：断完就没机会了。
       这条走 UDP，电脑那头能看到"关机"事件，是掉电现场的唯一痕迹。 */
    (void)printf("[shutdown] 开关机按钮长按 %lums => 开启OUT00，断开BMS常闭保持触点\n",
                 (unsigned long)held_ms);

    /* 事件日志留在 RAM（掉电即失），但接口先接上 —— 将来 storage_service
       做掉电保存时，这条就会跟着一起落盘。 */
    amr_log_write((amr_time_us_t)(held_ms * 1000u), AMR_LOG_WARN,
                  AMR_LOG_EV_SHUTDOWN, held_ms, 0u);

    /* 给网络一点时间把上面那行发出去。
       这不是"等硬件"，纯粹是让 UDP 报文有机会离开 —— 否则掉电太快，
       电脑那头只能看到"日志突然断了"，看不出是主动关机还是板子挂了。
       ⚠️ 这 50ms 会计入总关机时间（3s + 50ms），无妨。 */
    vTaskDelay(pdMS_TO_TICKS(50));

    (void)amr_bms_hold_release();
}

/* ------------------------------------------------------------------ */
/* 每拍                                                                */
/* ------------------------------------------------------------------ */

void amr_shutdown_tick(bool button_pressed, uint32_t now_ms)
{
    if (s_executed) {
        return;
    }

    /* 边界 1：宽限期。见 shutdown.h —— 防"一开机就关机"的死循环。 */
    if (now_ms < AMR_SHUTDOWN_GRACE_MS) {
        return;
    }

    if (!button_pressed) {
        /* 边界 2：松开即清零。用时刻差判断，所以这里只需复位状态。 */
        s_tracking = false;
        s_held_ms  = 0u;
        return;
    }

    if (!s_tracking) {
        s_tracking       = true;
        s_press_start_ms = now_ms;
    }

    s_held_ms = now_ms - s_press_start_ms;

    if (s_held_ms >= AMR_SHUTDOWN_HOLD_MS) {
        /* 边界 3：不可逆。置标志在前，避免 delay 期间被重入。 */
        s_executed = true;
        shutdown_execute(s_held_ms);
    }
}

bool amr_shutdown_executed(void)
{
    return s_executed;
}

uint32_t amr_shutdown_held_ms(void)
{
    return s_held_ms;
}
