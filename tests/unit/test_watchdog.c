/**
 * @file    test_watchdog.c
 * @brief   一级看门狗健康位汇总的单测。
 *
 * 被验证的核心安全规则：
 *   **任何一个受监督任务超期，都必须导致"禁止喂狗"。**
 *
 * 这条规则一旦失效，看门狗就退化成"检测调度器是否还在转"的摆设 ——
 * 而调度器恰恰是最不容易坏的部分。所以这里的用例不测实现细节，
 * 只反复验证这一条不变量在各种边界下成立。
 */
#include "watchdog_if.h"
#include "watchdog_service.h"

#include "amr_test.h"

/* 便捷：把除 mech/diag 之外的常用任务全部报到同一时刻。
   注意 supervisor 也在其中 —— 实际运行时它由 SupervisorTask 自己上报。 */
static void report_all(amr_time_us_t now)
{
    (void)watchdog_service_alive(AMR_WD_SAFETY,     now);
    (void)watchdog_service_alive(AMR_WD_CANOPEN,    now);
    (void)watchdog_service_alive(AMR_WD_MOTION,     now);
    (void)watchdog_service_alive(AMR_WD_MECHANISM,  now);
    (void)watchdog_service_alive(AMR_WD_SUPERVISOR, now);
    (void)watchdog_service_alive(AMR_WD_DEVICE,     now);
    (void)watchdog_service_alive(AMR_WD_DMX,        now);
    (void)watchdog_service_alive(AMR_WD_DIAG,       now);
}

/**
 * @brief 上报除 skip 之外的全部受监督任务。
 *
 * 用来构造"**只有**某个任务超期"的场景。注意必须用它而不是 report_all()：
 * 所有任务共用一个时钟，若把它们一起刷新，最紧的那个时限（Safety 的 10 ms）
 * 总会先超期，测出来的就不是我们想验证的那个任务了。
 */
static void report_all_but(amr_wd_task_t skip, amr_time_us_t now)
{
    unsigned i;

    for (i = 0u; i < (unsigned)AMR_WD_COUNT; i++) {
        if ((amr_wd_task_t)i == skip) {
            continue;
        }
        if (amr_wd_deadline_us((amr_wd_task_t)i) == 0u) {
            continue;   /* 事件驱动任务不接受上报 */
        }
        (void)watchdog_service_alive((amr_wd_task_t)i, now);
    }
}

void test_watchdog(void)
{
    /* ---------- 启动阶段：还什么都没上报，不允许喂狗 ---------- */
    TEST_BEGIN("从未上报时禁止喂狗（启动阶段行为）");
    watchdog_service_init();
    TEST_CHECK(!watchdog_service_check(0u));
    TEST_CHECK(!watchdog_service_check(1000000u));
    TEST_EQ(watchdog_service_first_late(0u), AMR_WD_SAFETY);  /* 第一个不合格的 */

    /* 但"尚未上报"**不计入** unhealthy：它不是超期，只是启动瞬态。
       否则这个"只要非零就说明系统曾濒临复位"的告警每次上电都必然非零。
       实测依据：首次上板后 wd_bad 恒为 1。真正的超期记账见下方用例。 */
    TEST_EQ(watchdog_service_unhealthy_count(), 0u);

    /* ---------- 全部上报后放行 ---------- */
    TEST_BEGIN("全部任务上报后允许喂狗");
    watchdog_service_init();
    report_all(1000u);
    TEST_CHECK(watchdog_service_check(1000u));
    TEST_EQ(watchdog_service_first_late(1000u), AMR_WD_COUNT);  /* 无超期 */
    TEST_EQ(watchdog_service_unhealthy_count(), 0u);

    /* ---------- 时限边界 ---------- */
    /* SafetyTask 时限 10 ms，上报时刻 1000 us */
    TEST_BEGIN("时限边界：恰好到期仍算健康，超出 1 us 即不合格");
    TEST_CHECK(watchdog_service_check(1000u + 10000u));          /* 正好到点 */
    TEST_CHECK(watchdog_service_check(1000u + 10001u) == false); /* 超 1 us */

    /* ---------- 单个任务超期（核心不变量） ---------- */
    TEST_BEGIN("关键不变量：任一任务超期即禁止喂狗");
    watchdog_service_init();

    /* 构造"只有 DevicePollTask 停报"的场景。
       其余任务在判定前一瞬间再报一次，把它们的时限干扰排除掉。 */
    {
        const amr_time_us_t t0 = 1000000u;
        const amr_time_us_t t_dev_dl = amr_wd_deadline_us(AMR_WD_DEVICE);  /* 1.5 s */

        report_all(t0);                                 /* 全部在 t0 上报一次（含 DEVICE） */
        report_all_but(AMR_WD_DEVICE, t0 + t_dev_dl);   /* 其余保持新鲜，DEVICE 停报 */

        /* DEVICE 正好到点：仍算健康 */
        TEST_CHECK(watchdog_service_check(t0 + t_dev_dl));

        /* 超出 1 us：必须禁止喂狗，且指认的就是 DEVICE */
        TEST_CHECK(!watchdog_service_check(t0 + t_dev_dl + 1u));
        TEST_EQ(watchdog_service_first_late(t0 + t_dev_dl + 1u), AMR_WD_DEVICE);
    }

    /* ---------- 事件驱动任务不参与判定 ---------- */
    TEST_BEGIN("事件驱动任务不上报也不影响判定（否则必然误复位）");
    watchdog_service_init();

    /* 事件驱动任务的时限必须是 0，且上报会被明确拒绝 */
    TEST_EQ(amr_wd_deadline_us(AMR_WD_MICROROS), 0u);
    TEST_EQ(amr_wd_deadline_us(AMR_WD_STORAGE),  0u);
    TEST_EQ(watchdog_service_alive(AMR_WD_MICROROS, 1000u), AMR_ERR_PARAM);
    TEST_EQ(watchdog_service_alive(AMR_WD_STORAGE,  1000u), AMR_ERR_PARAM);

    /* 它们从未上报，但不应阻止喂狗。
       ⚠️ 时间点要选在所有周期任务仍在时限内的范围内（Safety 最紧，10 ms）——
       否则判定会因为别的任务超期而为 false，就证明不了"事件驱动任务被排除"了。 */
    report_all(1000u);
    TEST_CHECK(watchdog_service_check(1000u));
    TEST_CHECK(watchdog_service_check(11000u));

    /* ---------- 入参与越界 ---------- */
    TEST_BEGIN("入参校验");
    TEST_EQ(watchdog_service_alive((amr_wd_task_t)AMR_WD_COUNT, 0u), AMR_ERR_PARAM);
    TEST_EQ(watchdog_service_alive((amr_wd_task_t)99, 0u), AMR_ERR_PARAM);
    TEST_EQ(amr_wd_deadline_us((amr_wd_task_t)99), 0u);
    TEST_CHECK(amr_wd_task_name((amr_wd_task_t)99) != NULL);
    TEST_EQ(amr_wd_task_name(AMR_WD_SAFETY)[0], 's');
    TEST_EQ(watchdog_service_late_count((amr_wd_task_t)99), 0u);

    /* ---------- 计数与诊断 ---------- */
    TEST_BEGIN("超期次数与上报次数可查（二级监督要用）");
    watchdog_service_init();
    TEST_EQ(watchdog_service_report_count(AMR_WD_SAFETY), 0u);

    (void)watchdog_service_alive(AMR_WD_SAFETY, 1000u);
    (void)watchdog_service_alive(AMR_WD_SAFETY, 2000u);
    TEST_EQ(watchdog_service_report_count(AMR_WD_SAFETY), 2u);

    report_all(3000u);
    TEST_EQ(watchdog_service_late_count(AMR_WD_SAFETY), 0u);

    /* 连续 3 次判定为超期，计数应累加到 3 */
    (void)watchdog_service_check(100000u);
    (void)watchdog_service_check(100001u);
    (void)watchdog_service_check(100002u);
    TEST_EQ(watchdog_service_late_count(AMR_WD_SAFETY), 3u);
    TEST_EQ(watchdog_service_unhealthy_count(), 3u);

    /* ---------- 时间回绕 ---------- */
    TEST_BEGIN("回绕安全：跨过 uint32 时间基回绕点仍正确");
    watchdog_service_init();
    /* 在回绕点前一刻上报 */
    report_all(0xFFFFFFFFu - 1000u);
    /* 回绕之后，时间差只有 200 us，应判健康 */
    TEST_CHECK(watchdog_service_check(0xFFFFFFFFu - 1000u + 200u));
    /* 回绕之后时间差超过 SafetyTask 的 10 ms，应判超期 */
    report_all(0xFFFFFFFFu - 1000u);
    TEST_CHECK(!watchdog_service_check(0xFFFFFFFFu - 1000u + 10001u));

    /* ---------- 重新初始化 ---------- */
    TEST_BEGIN("重新 init 后回到未上报状态");
    watchdog_service_init();
    TEST_EQ(watchdog_service_report_count(AMR_WD_SAFETY), 0u);
    TEST_EQ(watchdog_service_late_count(AMR_WD_SAFETY), 0u);
    TEST_EQ(watchdog_service_unhealthy_count(), 0u);
    TEST_CHECK(!watchdog_service_check(0u));
}
