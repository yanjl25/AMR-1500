/**
 * @file    test_di_filter.c
 * @brief   开关量输入消抖的单测。
 *
 * 这组测试针对的是**板子上复现不出来的故障**：多一个边沿、少一个边沿、
 * 持续抖动把输入"卡死"在原值。手动按开关测不出这些，只能把采样序列
 * 直接灌进状态机。
 *
 * 参数按本工程实际取值：SafetyTask 周期 1ms，所以
 *   need       = 8    -> 8ms 去抖
 *   window_len = 100  -> 100ms 失稳窗口
 *   edge_limit = 8    -> 100ms 内 8 个边沿即判失稳
 */
#include "di_filter.h"
#include "amr_test.h"

#define NEED        8u
#define WIN         100u
#define EDGE_LIM    8u

/* 连续喂 n 次同一个值，返回最后一次的生效输出。 */
static bool feed(amr_di_filter_t *f, bool raw, unsigned n)
{
    bool out = raw;

    for (unsigned i = 0u; i < n; i++) {
        out = amr_di_filter_step(f, raw);
    }
    return out;
}

void test_di_filter(void)
{
    amr_di_filter_t f;

    /* ---------- 初值 ---------- */
    TEST_BEGIN("上电初值 = 传入的失效安全值");
    amr_di_filter_init(&f, true, NEED, true, WIN, EDGE_LIM);
    TEST_CHECK(amr_di_filter_step(&f, true) == true);
    amr_di_filter_init(&f, false, NEED, true, WIN, EDGE_LIM);
    TEST_CHECK(amr_di_filter_step(&f, false) == false);

    /* ---------- 一致计数：恰好 need 次才翻转 ---------- */
    TEST_BEGIN("连续 need 次才翻转，第 need-1 次不动");
    amr_di_filter_init(&f, false, NEED, true, WIN, EDGE_LIM);
    TEST_CHECK(feed(&f, true, NEED - 1u) == false);   /* 差一次，不许翻 */
    TEST_CHECK(amr_di_filter_step(&f, true) == true); /* 第 need 次，翻 */

    TEST_BEGIN("翻转后继续同值保持稳定");
    TEST_CHECK(feed(&f, true, 50u) == true);

    /* ---------- 抗毛刺 ---------- */
    TEST_BEGIN("单次毛刺被吞掉（不得产生边沿）");
    amr_di_filter_init(&f, false, NEED, true, WIN, EDGE_LIM);
    TEST_CHECK(amr_di_filter_step(&f, true) == false);   /* 一个毛刺 */
    TEST_CHECK(feed(&f, false, 20u) == false);           /* 回到原值 */

    TEST_BEGIN("累积到 need-1 次后回退，计数必须清零");
    TEST_CHECK(feed(&f, true, NEED - 1u) == false);
    TEST_CHECK(feed(&f, false, 1u) == false);
    /* 重新累计，仍需完整 need 次 —— 若计数没清零，这里会提前翻转 */
    TEST_CHECK(feed(&f, true, NEED - 1u) == false);

    /* ---------- 失稳检测：交替抖动 ---------- */
    TEST_BEGIN("交替抖动：主输出不翻转，但窗口结束后强制取失效安全值");
    amr_di_filter_init(&f, false, NEED, /*fail_safe=*/true, WIN, EDGE_LIM);
    {
        bool out = false;

        /* 一个完整窗口内每采样都变一次 -> 边沿数远超门限 */
        for (unsigned i = 0u; i < WIN; i++) {
            out = amr_di_filter_step(&f, (i & 1u) != 0u);
        }
        TEST_CHECK(f.forced);
        TEST_CHECK(out == true);              /* 强制取 fail_safe */
        TEST_CHECK(f.stable == false);        /* 内部稳定值未被污染 */
    }

    TEST_BEGIN("失稳恢复：下一个窗口边沿少就自动解除");
    TEST_CHECK(feed(&f, false, WIN) == false);
    TEST_CHECK(!f.forced);

    /* ---------- 正常翻转不得被误判为失稳 ---------- */
    TEST_BEGIN("一次正常翻转只产生 1 个边沿，不触发失稳");
    amr_di_filter_init(&f, false, NEED, true, WIN, EDGE_LIM);
    TEST_CHECK(feed(&f, true, NEED) == true);
    TEST_CHECK(feed(&f, true, WIN) == true);   /* 跨过一个完整窗口 */
    TEST_CHECK(!f.forced);

    TEST_BEGIN("周期性真实动作：门限必须按真实动作率来定，不能照抄");
    /* 每 20 次采样动一次 -> 一个 100 次采样的窗口产生 10 个边沿。
       门限 8 会判失稳，门限 20 不会 —— 两条都断言，把这个"最容易配错
       的地方"变成可执行的说明：门限选小了会把正常动作误判成故障。 */
    amr_di_filter_init(&f, false, NEED, true, WIN, EDGE_LIM);
    for (unsigned cycle = 0u; cycle < 6u; cycle++) {
        (void)feed(&f, true, NEED);
        (void)feed(&f, false, 20u - NEED);
    }
    TEST_CHECK(f.forced);                    /* 门限 8  -> 判失稳 */

    amr_di_filter_init(&f, false, NEED, true, WIN, 20u);
    for (unsigned cycle = 0u; cycle < 6u; cycle++) {
        (void)feed(&f, true, NEED);
        (void)feed(&f, false, 20u - NEED);
    }
    TEST_CHECK(!f.forced);                   /* 门限 20 -> 不判失稳 */

    /* ---------- 门限下界保护 ---------- */
    TEST_BEGIN("need=0 提到 1：等价于不消抖，但不得崩溃");
    amr_di_filter_init(&f, false, 0u, true, WIN, EDGE_LIM);
    TEST_CHECK(amr_di_filter_step(&f, true) == true);

    TEST_BEGIN("window_len=0 提到 1：窗口不会永远不结束");
    amr_di_filter_init(&f, false, NEED, true, 0u, EDGE_LIM);
    TEST_CHECK(amr_di_filter_step(&f, false) == false);

    TEST_BEGIN("edge_limit=0 提到 1：稳定输入不会永久判失稳");
    amr_di_filter_init(&f, false, NEED, false, WIN, 0u);
    TEST_CHECK(feed(&f, false, WIN * 2u) == false);
    TEST_CHECK(!f.forced);

    /* ---------- 入参防护 ---------- */
    TEST_BEGIN("NULL 防护");
    amr_di_filter_init(NULL, true, NEED, true, WIN, EDGE_LIM);  /* 不得崩溃 */
    TEST_CHECK(amr_di_filter_step(NULL, true) == false);
}
