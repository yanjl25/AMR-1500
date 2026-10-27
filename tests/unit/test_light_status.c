#include "amr_test.h"
#include "state_snapshot.h"

void test_light_status(void)
{
    state_snapshot_t s;
    state_dmx_t d = {0};
    uint32_t age;
    TEST_BEGIN("灯带初始化不能当作已发送或灯带在线");
    state_snapshot_init(); state_snapshot_read(&s);
    TEST_CHECK(!state_snapshot_dmx_valid(&s.dmx, 0u, &age));
    TEST_EQ(age, UINT32_MAX); TEST_CHECK(!s.dmx.last_send_ok);
    TEST_BEGIN("发送失败仍可提供新鲜有效的诊断，源时间独立");
    d.sampled = true; d.stamp = 1000000u; d.last_send_ok = false;
    d.frames = 10u; d.errors = 2u; d.target_rgb[0] = 255u;
    d.target_rgb[11] = 127u; d.mode[3] = 3u; d.freq_hz[3] = 2u;
    state_snapshot_set_dmx(&d); state_snapshot_read(&s);
    TEST_CHECK(state_snapshot_dmx_valid(&s.dmx, 1500000u, &age));
    TEST_EQ(age, 500u); TEST_CHECK(!s.dmx.last_send_ok);
    TEST_EQ(s.dmx.frames, 10u); TEST_EQ(s.dmx.errors, 2u);
    TEST_EQ(s.dmx.target_rgb[0], 255u); TEST_EQ(s.dmx.target_rgb[11], 127u);
    TEST_EQ(s.dmx.mode[3], 3u); TEST_EQ(s.dmx.freq_hz[3], 2u);
    state_snapshot_refresh(2000000u, 100000u); state_snapshot_read(&s);
    TEST_CHECK(!state_snapshot_dmx_valid(&s.dmx, 2000000u, &age));
    TEST_EQ(age, 1000u);
    TEST_BEGIN("零时间戳与微秒回绕合法；复位清除旧灯效");
    d.stamp = 0u; d.last_send_ok = true;
    TEST_CHECK(state_snapshot_dmx_valid(&d, 0u, NULL));
    d.stamp = UINT32_MAX - 499u;
    TEST_CHECK(state_snapshot_dmx_valid(&d, 500u, &age)); TEST_EQ(age, 1u);
    TEST_CHECK(!state_snapshot_dmx_valid(NULL, 0u, &age)); TEST_EQ(age, UINT32_MAX);
    state_snapshot_set_dmx(&d); state_snapshot_init(); state_snapshot_read(&s);
    TEST_CHECK(!s.dmx.sampled && !s.dmx.last_send_ok);
    TEST_EQ(s.dmx.target_rgb[0], 0u); TEST_EQ(s.dmx.mode[3], 0u);
}
