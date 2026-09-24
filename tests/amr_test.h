/**
 * @file    amr_test.h
 * @brief   极简单测框架 —— 不引入任何第三方依赖。
 *
 * 选择自己写的原因：Unity/Ceedling 需要额外的包管理和构建胶水，而我们需要
 * 的只是「能断言、能计数、失败时退出码非零」。依赖越少，CI 越不容易坏。
 */
#ifndef AMR_TEST_H
#define AMR_TEST_H

#include <stdio.h>

extern int amr_test_checks;
extern int amr_test_failures;

void amr_test_begin(const char *name);
void amr_test_check(int cond, const char *expr, const char *file, int line);
void amr_test_eq_long(long got, long want, const char *expr,
                      const char *file, int line);

/** @brief 打印当前用例名。 */
#define TEST_BEGIN(name) amr_test_begin(name)

/** @brief 断言表达式为真。 */
#define TEST_CHECK(cond) \
    amr_test_check((cond) ? 1 : 0, #cond, __FILE__, __LINE__)

/** @brief 断言两个整数相等，失败时打印实际值与期望值。 */
#define TEST_EQ(got, want) \
    amr_test_eq_long((long)(got), (long)(want), #got, __FILE__, __LINE__)

#endif /* AMR_TEST_H */
