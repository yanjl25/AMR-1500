/**
 * @file    test_validity.c
 * @brief   时间基与有效性判定的单测。
 *
 * 这组测试的重点是**回绕安全**：系统连续运行约 71 分钟会跨过 uint32 微秒
 * 计数器的回绕点，任何一处直接比较大小都会在那里出错，且极难复现。
 */
#include "amr_types.h"
#include "amr_test.h"

void test_validity(void)
{
    amr_validity_t v;

    TEST_BEGIN("amr_validity_ok : seq=0 表示从未写入，恒无效");
    v.seq = 0u;
    v.stamp = 100u;
    v.valid_until = 0u;
    TEST_CHECK(!amr_validity_ok(&v, 100u));
    TEST_CHECK(!amr_validity_ok(&v, 0u));

    TEST_BEGIN("amr_validity_ok : valid_until=0 表示永不过期");
    v.seq = 1u;
    v.stamp = 100u;
    v.valid_until = 0u;
    TEST_CHECK(amr_validity_ok(&v, 12345u));
    TEST_CHECK(amr_validity_ok(&v, 0xFFFFFFFFu));

    TEST_BEGIN("amr_validity_ok : 正常有效期");
    v.seq = 1u;
    v.stamp = 1000u;
    v.valid_until = 2000u;
    TEST_CHECK(amr_validity_ok(&v, 1000u));
    TEST_CHECK(amr_validity_ok(&v, 1999u));
    TEST_CHECK(!amr_validity_ok(&v, 2000u));  /* 到达即视为过期 */
    TEST_CHECK(!amr_validity_ok(&v, 2001u));

    TEST_BEGIN("amr_validity_ok : 跨计数器回绕");
    v.seq = 1u;
    v.stamp = 0xFFFFFF00u;
    v.valid_until = 0x000F4140u;              /* 已回绕 */
    TEST_CHECK(amr_validity_ok(&v, 0xFFFFFF80u));  /* 回绕前 */
    TEST_CHECK(amr_validity_ok(&v, 0x00001000u));  /* 回绕后 */

    TEST_BEGIN("amr_time_reached");
    TEST_CHECK(amr_time_reached(1000u, 1000u));
    TEST_CHECK(amr_time_reached(1001u, 1000u));
    TEST_CHECK(!amr_time_reached(999u, 1000u));
    TEST_CHECK(amr_time_reached(0x00000010u, 0xFFFFFFF0u));  /* 回绕后已到达 */

    TEST_BEGIN("amr_time_diff");
    TEST_EQ(amr_time_diff(1500u, 1000u), 500u);
    TEST_EQ(amr_time_diff(0x00000100u, 0xFFFFFF00u), 0x200u);  /* 回绕差 */

    TEST_BEGIN("amr_clamp_i32");
    TEST_EQ(amr_clamp_i32(5, 0, 10), 5);
    TEST_EQ(amr_clamp_i32(-5, 0, 10), 0);
    TEST_EQ(amr_clamp_i32(50, 0, 10), 10);
    TEST_EQ(amr_clamp_i32(0, 0, 10), 0);
    TEST_EQ(amr_clamp_i32(10, 0, 10), 10);
}
