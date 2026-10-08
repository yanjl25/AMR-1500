/**
 * @file    test_log_service.c
 * @brief   事件日志环形缓冲的单测。
 *
 * 重点在**环形语义**：满之后到底丢了哪一条、丢了多少、索引方向对不对。
 * 这类错误在板子上表现为"日志看起来一切正常，但少了关键的那几条"——
 * 正是出事时最需要日志的场合，所以必须在这里钉死。
 */
#include "log_service.h"
#include "amr_test.h"

/* 写一条：时间戳用事件码本身，便于断言时一并核对。 */
static void w(uint16_t code)
{
    amr_log_write((amr_time_us_t)code * 1000u, AMR_LOG_INFO, code, 0u, 0u);
}

/* 把最新 n 条的事件码按"新 -> 旧"取出来。 */
static bool order_newest_first(uint16_t *out, uint32_t n)
{
    amr_log_entry_t e;

    for (uint32_t i = 0u; i < n; i++) {
        if (!amr_log_get(i, &e)) {
            return false;
        }
        out[i] = e.code;
    }
    return true;
}

void test_log_service(void)
{
    amr_log_entry_t e;
    uint16_t codes[AMR_LOG_CAPACITY];

    /* ---------- 空缓冲 ---------- */
    TEST_BEGIN("空缓冲：计数为 0、取不出条目");
    amr_log_init();
    TEST_EQ(amr_log_count(), 0u);
    TEST_EQ(amr_log_overwritten(), 0u);
    TEST_CHECK(!amr_log_latest(&e));
    TEST_CHECK(!amr_log_get(0u, &e));
    TEST_CHECK(!amr_log_get(999u, &e));

    /* ---------- 未满 ---------- */
    TEST_BEGIN("未满：按写入顺序可取回，idx=0 是最新");
    amr_log_init();
    w(0x1001u);
    w(0x1002u);
    w(0x1003u);
    TEST_EQ(amr_log_count(), 3u);
    TEST_EQ(amr_log_overwritten(), 0u);
    TEST_CHECK(order_newest_first(codes, 3u));
    TEST_EQ(codes[0], 0x1003u);
    TEST_EQ(codes[1], 0x1002u);
    TEST_EQ(codes[2], 0x1001u);
    TEST_CHECK(!amr_log_get(3u, &e));      /* 只写了 3 条，第 4 条不存在 */

    /* ---------- 字段完整保留 ---------- */
    TEST_BEGIN("条目字段完整保留（stamp / level / code / a / b）");
    amr_log_init();
    amr_log_write(0xDEADBEEFu, AMR_LOG_FATAL, 0xABCDu, 0x11223344u, 0x55667788u);
    TEST_CHECK(amr_log_latest(&e));
    TEST_EQ(e.stamp, 0xDEADBEEFu);
    TEST_EQ(e.level, (long)AMR_LOG_FATAL);
    TEST_EQ(e.code, 0xABCDu);
    TEST_EQ(e.a, 0x11223344u);
    TEST_EQ(e.b, 0x55667788u);
    TEST_EQ(e.rsv, 0u);

    /* ---------- 恰好写满 ---------- */
    TEST_BEGIN("恰好写满：不产生覆盖");
    amr_log_init();
    for (uint32_t i = 0u; i < AMR_LOG_CAPACITY; i++) {
        w((uint16_t)i);
    }
    TEST_EQ(amr_log_count(), AMR_LOG_CAPACITY);
    TEST_EQ(amr_log_overwritten(), 0u);
    TEST_CHECK(order_newest_first(codes, AMR_LOG_CAPACITY));
    TEST_EQ(codes[0], (uint16_t)(AMR_LOG_CAPACITY - 1u));   /* 最新 */
    TEST_EQ(codes[AMR_LOG_CAPACITY - 1u], 0u);              /* 最旧 */

    /* ---------- 溢出：丢的是最旧的 ---------- */
    TEST_BEGIN("溢出 1 条：丢最旧、留最新，覆盖计数 +1");
    w(0xBEEFu);
    TEST_EQ(amr_log_count(), AMR_LOG_CAPACITY + 1u);
    TEST_EQ(amr_log_overwritten(), 1u);
    TEST_CHECK(order_newest_first(codes, AMR_LOG_CAPACITY));
    TEST_EQ(codes[0], 0xBEEFu);                             /* 新写的是最新 */
    TEST_EQ(codes[AMR_LOG_CAPACITY - 1u], 1u);              /* 最旧的 0 已被丢 */
    TEST_CHECK(!amr_log_get(AMR_LOG_CAPACITY, &e));         /* 被丢的确实取不到 */

    /* ---------- 大量溢出 ---------- */
    TEST_BEGIN("溢出远多于容量：计数与覆盖数都对得上");
    amr_log_init();
    for (uint32_t i = 0u; i < AMR_LOG_CAPACITY * 5u + 7u; i++) {
        w((uint16_t)i);
    }
    TEST_EQ(amr_log_count(), AMR_LOG_CAPACITY * 5u + 7u);
    TEST_EQ(amr_log_overwritten(), AMR_LOG_CAPACITY * 5u + 7u - AMR_LOG_CAPACITY);
    TEST_CHECK(order_newest_first(codes, AMR_LOG_CAPACITY));
    TEST_EQ(codes[0], (uint16_t)(AMR_LOG_CAPACITY * 5u + 7u - 1u));
    TEST_EQ(codes[AMR_LOG_CAPACITY - 1u],
            (uint16_t)(AMR_LOG_CAPACITY * 5u + 7u - AMR_LOG_CAPACITY));

    /* ---------- 重入 ---------- */
    TEST_BEGIN("重新 init 后回到空缓冲");
    amr_log_init();
    TEST_EQ(amr_log_count(), 0u);
    TEST_EQ(amr_log_overwritten(), 0u);
    TEST_CHECK(!amr_log_latest(&e));

    /* ---------- 入参 ---------- */
    TEST_BEGIN("入参：out 为 NULL 一律返回 false，不崩溃");
    w(1u);
    TEST_CHECK(!amr_log_get(0u, NULL));
    TEST_CHECK(!amr_log_latest(NULL));

    /* ---------- 打包约定 ---------- */
    TEST_BEGIN("条目恰好 16 字节（结构体填充不得浪费：每条省 4 字节即省 25%）");
    TEST_EQ(sizeof(amr_log_entry_t), 16u);

    /* 注：容量常量与缓冲区长度**不需要**在测试里核对 —— 数组本身就是用
       AMR_LOG_CAPACITY 定长的（见 log_service.c），二者不可能不一致。
       真正会悄悄变质的是结构体大小，故上一行守它。 */
}
