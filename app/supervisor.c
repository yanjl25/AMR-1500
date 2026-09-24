/**
 * @file    supervisor.c
 * @brief   SupervisorTask —— 承载 watchdog_service，并作为**全系统唯一喂狗点**。
 *
 * 位置说明：本任务放在 app/（最上层）而不是 services/，是因为它同时要用到
 *   - watchdog_service（L5，纯逻辑，判"允不允许喂狗"）
 *   - platform/watchdog.h（L0，真正执行喂狗）
 * 只有最上层能同时合法地碰这两者。放在 services/ 里会让 L5 反向依赖 L1 的
 * 硬件细节（分层检查会拦下来）。
 *
 * 「唯一喂狗点」这条约束的价值：喂狗这个副作用只有一处，代码审查时可以
 * 一眼确认没有其它地方在偷偷喂。任何新增的喂狗调用都会立刻被发现。
 */
#include "supervisor.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>

#include "watchdog.h"
#include "watchdog_if.h"
#include "watchdog_service.h"

/* ------------------------------------------------------------------ */
/* 任务参数                                                            */
/* ------------------------------------------------------------------ */

#define SUPERVISOR_PERIOD_MS     10u
#define SUPERVISOR_STACK_WORDS   512u   /* 2 KB，与 5.4 的栈预算一致 */

/**
 * 超期告警的限流周期。
 *
 * 为什么必须限流：本任务周期 10 ms，而 UART4 @115200 打印一行约 60 字符
 * 需要约 5 ms。一旦进入超期状态就每周期打印，任务周期会被打印本身拖长，
 * 于是"超期"变成自我实现的预言 —— 告警动作反而加快了 IWDG 复位。
 * 限流到 1 Hz 后，告警不再影响喂狗判定的时序。
 */
#define LATE_LOG_PERIOD_MS       1000u

/* ------------------------------------------------------------------ */
/* 时刻换算                                                            */
/*                                                                     */
/* 目前还没有微秒级时基（platform/freertos_stats.c 的 DWT 只用于运行    */
/* 时间统计）。看门狗的时限是毫秒量级，用内核 tick 换算足够，也不必为此   */
/* 新占一个外设定时器。                                                */
/*                                                                     */
/* ⚠️ 已知限制：tick(ms) × 1000 在 uint32 下约 71 分钟回绕一次。         */
/*    与 amr_time_us_t 自身的回绕周期一致，且所有比较都是回绕安全的，    */
/*    因此不影响正确性。                                              */
/* ------------------------------------------------------------------ */

static amr_time_us_t now_us(void)
{
    return (amr_time_us_t)((uint32_t)xTaskGetTickCount() * 1000u);
}

/* ------------------------------------------------------------------ */
/* 任务主体                                                            */
/* ------------------------------------------------------------------ */

static void SupervisorTask(void *argument)
{
    TickType_t last_wake;
    TickType_t last_late_log = 0;
    (void)argument;

    last_wake = xTaskGetTickCount();

    for (;;) {
        amr_time_us_t now = now_us();

        /* 先自报，再汇总：本任务自己的健康位也要参与判定。
           顺序不能反 —— 反过来会让本任务永远显示为"上一周期的旧值"。 */
        (void)watchdog_service_alive(AMR_WD_SUPERVISOR, now);

        if (watchdog_service_check(now)) {
            /* 全部任务在线：允许喂狗 */
            amr_watchdog_hw_feed();
        } else {
            /* ------------------------------------------------------------------
             * 有任务超期 —— **刻意不喂狗**，让 IWDG 到期复位。
             *
             * 这里不尝试"救活"任何东西：
             *   一级看门狗的作用不是修复，而是让一个已经无法证明自己
             *   实时性的系统回到已知状态。任何"尽力恢复"的尝试都会引入
             *   新的失效路径，而且恰恰是在系统已经不可信的时候执行。
             *
             * 复位后由复位原因（AMR_RESET_IWDG）与日志定位到具体任务。
             * ------------------------------------------------------------------ */
            if ((xTaskGetTickCount() - last_late_log) >= pdMS_TO_TICKS(LATE_LOG_PERIOD_MS)) {
                amr_wd_task_t late = watchdog_service_first_late(now);

                last_late_log = xTaskGetTickCount();

                printf("[wd] TASK LATE: %s (deadline=%lu us, unhealthy=%lu) -> stop feeding\r\n",
                       amr_wd_task_name(late),
                       (unsigned long)amr_wd_deadline_us(late),
                       (unsigned long)watchdog_service_unhealthy_count());
            }
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(SUPERVISOR_PERIOD_MS));
    }
}

/* ------------------------------------------------------------------ */
/* 创建                                                                */
/* ------------------------------------------------------------------ */

amr_rc_t amr_supervisor_start(void)
{
    static StaticTask_t tcb;
    static StackType_t  stack[SUPERVISOR_STACK_WORDS];

    watchdog_service_init();

    if (xTaskCreateStatic(SupervisorTask,
                          "supervisor",
                          SUPERVISOR_STACK_WORDS,
                          NULL,
                          4u,          /* 中高优先级，与 5.4 一致 */
                          stack,
                          &tcb) == NULL) {
        return AMR_ERR_IO;
    }

    return AMR_OK;
}
