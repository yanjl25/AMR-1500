/**
 * @file    test_task_table.c
 * @brief   任务表的单测 —— 验证表自身的一致性，以及它与看门狗、调度器的约束。
 *
 * 为什么值得测一张"数据表"：
 *   任务周期、优先级、栈预算、看门狗时限这四件事必须互相一致，而它们之间
 *   的关系**编译器检查不了**。写错了不会报错，只会表现为"某个任务莫名被
 *   复位""某个任务永远抢不到 CPU""栈悄悄踩到邻座"—— 全是极难定位的故障。
 *
 *   把约束写成断言，就把它从"文档里的君子协定"变成"每次构建都会验证的事"。
 */
#include "task_table.h"
#include "watchdog_if.h"

#include "amr_test.h"

void test_task_table(void)
{
    const amr_task_desc_t *tbl;
    size_t count;
    size_t i;
    size_t j;

    tbl = amr_task_table(&count);

    /* ---------- 基本一致性 ---------- */
    TEST_BEGIN("表项数量与看门狗枚举一致");
    TEST_CHECK(tbl != NULL);
    TEST_EQ(count, (size_t)AMR_WD_COUNT);

    TEST_BEGIN("每个看门狗标识恰好出现一次（无重复、无遗漏）");
    {
        bool seen[AMR_WD_COUNT];
        size_t k;

        for (k = 0u; k < (size_t)AMR_WD_COUNT; k++) {
            seen[k] = false;
        }
        for (i = 0u; i < count; i++) {
            TEST_CHECK((unsigned)tbl[i].id < (unsigned)AMR_WD_COUNT);
            TEST_CHECK(!seen[tbl[i].id]);       /* 不得重复 */
            seen[(unsigned)tbl[i].id] = true;
        }
        for (k = 0u; k < (size_t)AMR_WD_COUNT; k++) {
            TEST_CHECK(seen[k]);                /* 不得遗漏 */
        }
    }

    TEST_BEGIN("每个任务都有非空名字");
    for (i = 0u; i < count; i++) {
        TEST_CHECK(tbl[i].name != NULL);
        TEST_CHECK(tbl[i].name[0] != '\0');
    }

    /* ---------- 栈预算与池容量必须吻合 ---------- */
    /* 这条是整套静态分配的关键：栈池是一块固定的数组，启动时按表切分。
       若有人改了表里的 stack_words 却忘了改 AMR_TASK_STACK_TOTAL_WORDS，
       运行期会踩到池边界之外。这里让它变成一个测试失败。 */
    TEST_BEGIN("栈池容量 == 各任务栈之和");
    {
        uint32_t total = 0u;

        for (i = 0u; i < count; i++) {
            total += tbl[i].stack_words;
            TEST_CHECK(tbl[i].stack_words > 0u);
        }
        TEST_EQ(total, AMR_TASK_STACK_TOTAL_WORDS);
        TEST_EQ(amr_task_stack_total_words(), AMR_TASK_STACK_TOTAL_WORDS);
    }

    /* 29.5 KB：DevicePollTask 3 KB，DiagnosisTask 2.5 KB，MicroRosTask 12 KB。
       这条断言把"预算"钉在指南 5.8 的承诺上 —— 改表就必须同步改它和文档。 */
    TEST_BEGIN("栈预算总量为 29.5 KB，诊断栈补足演示中仅208B的余量");
    TEST_EQ((unsigned long)AMR_TASK_STACK_TOTAL_WORDS * 4u, 29u * 1024u + 512u);

    /* ---------- 周期 / 时限 ---------- */
    /* 核心不变量：**周期与时限必须同为 0 或同为正数**。
       一个周期性任务若时限为 0，就等于不受看门狗监督（悄悄失去保护）；
       一个事件驱动任务若时限为正，就会因为"正常静默"被误判超期而复位。 */
    TEST_BEGIN("核心不变量：周期与时限同为 0 或同为正");
    for (i = 0u; i < count; i++) {
        const bool periodic = (tbl[i].period_ms != 0u);
        const bool watched  = (tbl[i].deadline_us != 0u);

        TEST_EQ((long)periodic, (long)watched);
    }

    TEST_BEGIN("受监督任务：时限 >= 周期，且不超过周期的 10 倍");
    for (i = 0u; i < count; i++) {
        uint64_t period_us;

        if (tbl[i].period_ms == 0u) {
            continue;
        }
        period_us = (uint64_t)tbl[i].period_ms * 1000u;

        /* 时限小于周期 -> 任务还没跑完下一轮就被判超期，属于配置错误 */
        TEST_CHECK((uint64_t)tbl[i].deadline_us >= period_us);
        /* 时限过宽 -> 看门狗形同虚设，失去"最长可接受失联时间"的意义 */
        TEST_CHECK((uint64_t)tbl[i].deadline_us <= period_us * 10u);
    }

    /* ---------- 优先级 ---------- */
    TEST_BEGIN("优先级落在合法范围且不超过预留上限");
    for (i = 0u; i < count; i++) {
        TEST_CHECK(tbl[i].priority <= (uint32_t)AMR_PRIO_MAX_USED);
    }

    /* 速率单调：周期短的任务优先级不得低于周期长的任务。
       这是单处理器上静态调度最有理论保障的分配方式 —— 有了它，
       "1 ms 安全环不会被慢任务挡住"就是一个可论证的结论，而不是经验。 */
    TEST_BEGIN("速率单调：周期越短优先级越高（允许同级并列）");
    for (i = 0u; i < count; i++) {
        for (j = 0u; j < count; j++) {
            if (tbl[i].period_ms == 0u || tbl[j].period_ms == 0u) {
                continue;
            }
            if (tbl[i].period_ms < tbl[j].period_ms) {
                TEST_CHECK(tbl[i].priority >= tbl[j].priority);
            }
        }
    }

    TEST_BEGIN("事件驱动任务的优先级不高于任何周期任务");
    for (i = 0u; i < count; i++) {
        if (tbl[i].period_ms != 0u) {
            continue;
        }
        for (j = 0u; j < count; j++) {
            if (tbl[j].period_ms == 0u) {
                continue;
            }
            TEST_CHECK(tbl[i].priority <= tbl[j].priority);
        }
    }

    /* ---------- 与 watchdog_if.h 的访问器一致 ---------- */
    TEST_BEGIN("访问器取回的时限/名字与表一致");
    for (i = 0u; i < count; i++) {
        TEST_EQ(amr_wd_deadline_us(tbl[i].id), tbl[i].deadline_us);
        TEST_CHECK(amr_wd_task_name(tbl[i].id) == tbl[i].name);
    }

    TEST_BEGIN("按标识查找与顺序遍历结果一致");
    for (i = 0u; i < count; i++) {
        TEST_CHECK(amr_task_desc(tbl[i].id) == &tbl[i]);
    }

    /* ---------- 事件驱动的两个任务必须真的被排除 ---------- */
    TEST_BEGIN("MicroRosTask 与 StorageTask 不参与一级看门狗");
    TEST_EQ(amr_wd_deadline_us(AMR_WD_MICROROS), 0u);
    TEST_EQ(amr_wd_deadline_us(AMR_WD_STORAGE), 0u);
}
