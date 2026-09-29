/**
 * @file    test_safety_channel.c
 * @brief   安全通道处理的单测：映射表完整性 + 归一化 + 消抖 + 表决输入。
 *
 * 这组测试的重点是**"某一路安全输入悄悄失效"**：
 * 漏掉一行映射、极性写反、或者新增了安全信号却忘了配通道 ——
 * 这三种错在板子上都表现为"那一路不起作用"，没有任何报错。
 */
#include "safety_channel.h"
#include "amr_test.h"

/* 空闲 = 全部引脚为**高**（板上 4.7K 上拉），即 raw_bits 全 1。 */
#define ALL_IDLE   0xFFu

/* 只把某一路拉低（其余保持高），喂 n 次。 */
static void feed_one_low(amr_di_ch_t ch, unsigned n)
{
    for (unsigned i = 0u; i < n; i++) {
        /* 空闲时所有引脚为高 (1)，目标通道拉低 (0) */
        const uint8_t word = (uint8_t)(0xFFu & ~(1u << (unsigned)ch));
        (void)amr_safety_channel_step(word);
    }
}

/* 全部引脚回到空闲（高），喂 n 次。 */
static void feed_all_idle(unsigned n)
{
    for (unsigned i = 0u; i < n; i++) {
        (void)amr_safety_channel_step(ALL_IDLE);
    }
}

static unsigned count_mapped(const amr_di_map_t *m, size_t n)
{
    unsigned c = 0u;

    for (size_t i = 0u; i < n; i++) {
        if ((unsigned)m[i].src < (unsigned)AMR_SSRC_COUNT) {
            c++;
        }
    }
    return c;
}

void test_safety_channel(void)
{
    const amr_di_map_t *map;
    size_t n = 0u;

    map = amr_safety_channel_map(&n);

    /* ---------- 表结构 ---------- */
    TEST_BEGIN("映射表每个 DI 通道恰好一行，且 ch 等于下标");
    TEST_EQ(n, (size_t)AMR_DI_COUNT);
    for (unsigned i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
        TEST_EQ((long)map[i].ch, (long)i);
    }

    TEST_BEGIN("当前所有通道都是低有效（app/tasks.c 的读失败兜底依赖这条）");
    /* 读 GPIO 失败时按 raw_bits=0（全低）喂进去，其语义等价于"全部有信号"——
       这只在**所有通道都是低有效**时成立。将来若某组 ICOM 改接 0V（PNP），
       这条会失败，提醒同时改 tasks.c 的兜底写法。 */
    for (unsigned i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
        TEST_CHECK(map[i].active_high == false);
    }

    TEST_BEGIN("每路消抖参数落在硬件文档建议的 5~20ms 区间");
    for (unsigned i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
        /* 调用周期 1ms，所以 need 的数值即毫秒 */
        TEST_CHECK(map[i].need >= 5u && map[i].need <= 20u);
        TEST_CHECK(map[i].window_len > map[i].need);   /* 否则正常翻转会误判失稳 */
        TEST_CHECK(map[i].edge_limit >= 1u);
    }

    /* ---------- 最关键的一条：参与表决的信号集合 ---------- */
    TEST_BEGIN("参与表决的信号恰好是这 5 个（新增信号必须同步配通道）");
    {
        unsigned seen[AMR_SSRC_COUNT];
        unsigned mapped = 0u;

        for (unsigned s = 0u; s < (unsigned)AMR_SSRC_COUNT; s++) {
            seen[s] = 0u;
        }
        for (unsigned i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
            if ((unsigned)map[i].src < (unsigned)AMR_SSRC_COUNT) {
                seen[map[i].src]++;
                mapped++;
            }
        }

        TEST_EQ(mapped, 5u);
        /* 被映射的 */
        TEST_EQ(seen[AMR_SSRC_ESTOP], 1u);
        TEST_EQ(seen[AMR_SSRC_BUMPER_FRONT], 1u);
        TEST_EQ(seen[AMR_SSRC_BUMPER_REAR], 1u);
        TEST_EQ(seen[AMR_SSRC_LIMIT_LIFT_UP], 1u);
        TEST_EQ(seen[AMR_SSRC_LIMIT_LIFT_DOWN], 1u);
        /* 明确**未**映射的：旋转限位两向（只有一个 DI，方向未定） */
        TEST_EQ(seen[AMR_SSRC_LIMIT_ARM_CW], 0u);
        TEST_EQ(seen[AMR_SSRC_LIMIT_ARM_CCW], 0u);
    }

    TEST_EQ(count_mapped(map, n), 5u);

    /* ---------- 空闲态 ---------- */
    TEST_BEGIN("上电初始化后：所有 DI 无信号，表决输入全为 false");
    amr_safety_channel_init();
    feed_all_idle(20u);
    for (unsigned i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
        TEST_CHECK(!amr_safety_channel_di((amr_di_ch_t)i));
    }
    {
        const bool *act = amr_safety_channel_active();
        for (unsigned s = 0u; s < (unsigned)AMR_SSRC_COUNT; s++) {
            TEST_CHECK(!act[s]);
        }
    }

    /* ---------- 消抖边界 ---------- */
    TEST_BEGIN("前防撞条(IN10)：低电平持续 need 次才认，少一次不认");
    amr_safety_channel_init();
    feed_all_idle(20u);
    feed_one_low(AMR_DI_IN10, AMR_DI_NEED_SAMPLES - 1u);
    TEST_CHECK(!amr_safety_channel_di(AMR_DI_IN10));
    TEST_CHECK(!amr_safety_channel_active()[AMR_SSRC_BUMPER_FRONT]);
    feed_one_low(AMR_DI_IN10, 1u);
    TEST_CHECK(amr_safety_channel_di(AMR_DI_IN10));
    TEST_CHECK(amr_safety_channel_active()[AMR_SSRC_BUMPER_FRONT]);

    TEST_BEGIN("信号消失后同样要消抖才恢复");
    feed_all_idle(AMR_DI_NEED_SAMPLES - 1u);
    TEST_CHECK(amr_safety_channel_di(AMR_DI_IN10));
    feed_all_idle(1u);
    TEST_CHECK(!amr_safety_channel_di(AMR_DI_IN10));

    /* ---------- 各通道独立、互不串扰 ---------- */
    TEST_BEGIN("后防撞条(IN11)独立于前防撞条(IN10)");
    amr_safety_channel_init();
    feed_all_idle(20u);
    feed_one_low(AMR_DI_IN11, AMR_DI_NEED_SAMPLES);
    TEST_CHECK(amr_safety_channel_active()[AMR_SSRC_BUMPER_REAR]);
    TEST_CHECK(!amr_safety_channel_active()[AMR_SSRC_BUMPER_FRONT]);

    TEST_BEGIN("急停反馈(IN13)映射到 ESTOP");
    amr_safety_channel_init();
    feed_all_idle(20u);
    feed_one_low(AMR_DI_IN13, AMR_DI_NEED_SAMPLES);
    TEST_CHECK(amr_safety_channel_active()[AMR_SSRC_ESTOP]);

    TEST_BEGIN("举升上下限位(IN00/IN01)分别映射，互不影响");
    amr_safety_channel_init();
    feed_all_idle(20u);
    feed_one_low(AMR_DI_IN00, AMR_DI_NEED_SAMPLES);
    TEST_CHECK(amr_safety_channel_active()[AMR_SSRC_LIMIT_LIFT_UP]);
    TEST_CHECK(!amr_safety_channel_active()[AMR_SSRC_LIMIT_LIFT_DOWN]);

    /* ---------- 未映射的通道：能读，但不进表决 ---------- */
    TEST_BEGIN("旋转原点(IN02)/限位(IN03)/预留(IN12) 可读但不影响表决");
    amr_safety_channel_init();
    feed_all_idle(20u);
    /* 三路必须**同时**保持低：feed_one_low 会把其余路拉回高 */
    for (unsigned i = 0u; i < AMR_DI_NEED_SAMPLES; i++) {
        const uint8_t word = (uint8_t)(0xFFu &
            ~((1u << (unsigned)AMR_DI_IN02) |
              (1u << (unsigned)AMR_DI_IN03) |
              (1u << (unsigned)AMR_DI_IN12)));
        (void)amr_safety_channel_step(word);
    }
    TEST_CHECK(amr_safety_channel_di(AMR_DI_IN02));
    TEST_CHECK(amr_safety_channel_di(AMR_DI_IN03));
    TEST_CHECK(amr_safety_channel_di(AMR_DI_IN12));
    {
        const bool *act = amr_safety_channel_active();
        for (unsigned s = 0u; s < (unsigned)AMR_SSRC_COUNT; s++) {
            TEST_CHECK(!act[s]);     /* 一个都不许被影响 */
        }
    }

    /* ---------- 失稳 → 取失效安全值 ---------- */
    TEST_BEGIN("前防撞条持续抖动：判失稳并强制为'有信号'");
    amr_safety_channel_init();
    feed_all_idle(20u);
    TEST_CHECK(!amr_safety_channel_unstable(AMR_DI_IN10));
    {
        /* 一个完整窗口内每采样翻转一次 */
        for (unsigned i = 0u; i < AMR_DI_WINDOW_SAMPLES; i++) {
            const uint8_t word =
                ((i & 1u) != 0u) ? (uint8_t)(0xFFu & ~(1u << AMR_DI_IN10))
                                 : 0xFFu;
            (void)amr_safety_channel_step(word);
        }
        TEST_CHECK(amr_safety_channel_unstable(AMR_DI_IN10));
        TEST_CHECK(amr_safety_channel_di(AMR_DI_IN10));        /* 强制有信号 */
        TEST_CHECK(amr_safety_channel_active()[AMR_SSRC_BUMPER_FRONT]);
    }

    /* ---------- 入参 ---------- */
    TEST_BEGIN("通道越界一律返回 false");
    TEST_CHECK(!amr_safety_channel_di((amr_di_ch_t)AMR_DI_COUNT));
    TEST_CHECK(!amr_safety_channel_di((amr_di_ch_t)99));
    TEST_CHECK(!amr_safety_channel_unstable((amr_di_ch_t)99));

    TEST_BEGIN("channel_map 允许 count 传 NULL");
    TEST_CHECK(amr_safety_channel_map(NULL) != NULL);
}
