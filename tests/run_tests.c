/**
 * @file    run_tests.c
 * @brief   PC 单测入口与框架实现。
 *
 * 跑法（不依赖任何硬件）：
 *     cmake -S . -B build/host -DAMR_TARGET=host
 *     cmake --build build/host
 *     ./build/host/amr_tests
 *
 * 退出码：0 = 全过，1 = 有失败。
 */
#include "amr_test.h"

int amr_test_checks = 0;
int amr_test_failures = 0;

void amr_test_begin(const char *name)
{
    printf("[CASE] %s\n", name);
}

void amr_test_check(int cond, const char *expr, const char *file, int line)
{
    amr_test_checks++;
    if (cond == 0) {
        amr_test_failures++;
        printf("   FAIL  %s:%d  %s\n", file, line, expr);
    }
}

void amr_test_eq_long(long got, long want, const char *expr,
                      const char *file, int line)
{
    amr_test_checks++;
    if (got != want) {
        amr_test_failures++;
        printf("   FAIL  %s:%d  %s\n         got %ld, want %ld\n",
               file, line, expr, got, want);
    }
}

/* 各测试套件（显式列出，不做自动注册 —— 免得靠链接器的行为） */
void test_validity(void);
void test_cmd_snapshot(void);
void test_state_snapshot(void);
void test_watchdog(void);
void test_task_table(void);
void test_di_filter(void);
void test_safety_supervisor(void);
void test_safety_channel(void);
void test_log_service(void);

int main(void)
{
    printf("=== AMR firmware host unit tests ===\n\n");

    test_validity();
    test_cmd_snapshot();
    test_state_snapshot();
    test_watchdog();
    test_task_table();
    test_di_filter();
    test_safety_supervisor();
    test_safety_channel();
    test_log_service();

    printf("\n=== %d checks, %d failures ===\n",
           amr_test_checks, amr_test_failures);

    if (amr_test_failures != 0) {
        printf("RESULT: FAIL\n");
        return 1;
    }

    printf("RESULT: PASS\n");
    return 0;
}
