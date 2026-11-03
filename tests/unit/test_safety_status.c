#include "amr_test.h"
#include "safety_status.h"
#include "safety_supervisor.h"
#include <string.h>

void test_safety_status(void)
{
    state_safety_t s;
    state_snapshot_t snapshot;
    bool active[AMR_SSRC_COUNT] = {false};
    unsigned i;
    TEST_BEGIN("未采样、首次时间零、TTL边界、IO失败与时间回绕");
    state_snapshot_init();
    state_snapshot_read(&snapshot);
    TEST_CHECK(!amr_safety_status_valid(&snapshot.safety, 0u));
    TEST_CHECK(!amr_safety_status_valid(NULL, 0u));
    amr_safety_init();
    TEST_EQ(amr_safety_update(active), AMR_OK);
    amr_safety_status_capture(0u, 1u, true, 0u, &s);
    TEST_CHECK(amr_safety_status_valid(&s, 0u));
    TEST_CHECK(amr_safety_status_valid(&s, 99999u));
    TEST_CHECK(!amr_safety_status_valid(&s, 100000u));
    amr_safety_status_capture(0u, 1u, false, 200u, &s);
    TEST_CHECK(!amr_safety_status_valid(&s, 200u));
    amr_safety_status_capture(0u, 1u, true, 200u, &s);
    TEST_CHECK(!amr_safety_status_valid(&s, 199u));
    amr_safety_status_capture(0u, 1u, true, 0xffffff00u, &s);
    TEST_CHECK(amr_safety_status_valid(&s, 0x100u));
    TEST_CHECK(!amr_safety_status_valid(&s, 0xffffff00u + 100000u));

    TEST_BEGIN("IN13当前DI与急停事件锁存独立，解除输入不解除锁存");
    active[AMR_SSRC_ESTOP] = true;
    TEST_EQ(amr_safety_update(active), AMR_OK);
    amr_safety_status_capture(0x80u, 0x81u, true, 1000u, &s);
    TEST_EQ(s.di_bits, 0x80u);
    TEST_EQ(s.do_bits, 0x81u);
    TEST_CHECK(s.estop);
    TEST_EQ(s.blocked_directions, 0xffu);
    TEST_EQ(amr_safety_clear(FAULT_BIT_ESTOP), AMR_ERR_STATE);
    active[AMR_SSRC_ESTOP] = false;
    TEST_EQ(amr_safety_update(active), AMR_OK);
    amr_safety_status_capture(0u, 1u, true, 2000u, &s);
    TEST_EQ(s.di_bits, 0u);
    TEST_CHECK(s.estop);
    TEST_EQ(s.blocked_directions, 0xffu);
    TEST_EQ(amr_safety_clear(FAULT_BIT_ESTOP), AMR_OK);
    amr_safety_status_capture(0u, 1u, true, 3000u, &s);
    TEST_CHECK(!s.estop);
    TEST_EQ(s.blocked_directions, 0u);

    TEST_BEGIN("防撞锁存映射与限位方向禁止不会混入急停锁存");
    active[AMR_SSRC_BUMPER_FRONT] = true;
    active[AMR_SSRC_BUMPER_REAR] = true;
    TEST_EQ(amr_safety_update(active), AMR_OK);
    amr_safety_status_capture(0x30u, 1u, true, 4000u, &s);
    TEST_CHECK(s.bumper_front && s.bumper_rear && !s.estop);
    TEST_EQ(s.blocked_directions, 0xffu);
    amr_safety_init();
    memset(active, 0, sizeof(active));
    for (i = AMR_SSRC_LIMIT_LIFT_UP; i < AMR_SSRC_COUNT; ++i) {
        memset(active, 0, sizeof(active));
        active[i] = true;
        TEST_EQ(amr_safety_update(active), AMR_OK);
        amr_safety_status_capture(0xffffu, 0xffffu, true, 5000u, &s);
        TEST_EQ(s.blocked_directions, 1u << (i + 1u));
        TEST_CHECK(!s.estop && !s.bumper_front && !s.bumper_rear);
        TEST_EQ(s.di_bits, 0xffu);
        TEST_EQ(s.do_bits, 0xffu);
    }
    TEST_BEGIN("快照复位与独立源时间，写入不会改变源戳");
    state_snapshot_set_safety(&s);
    state_snapshot_read(&snapshot);
    TEST_EQ(snapshot.safety.stamp, 5000u);
    TEST_EQ(snapshot.safety.blocked_directions, s.blocked_directions);
    TEST_CHECK(amr_safety_status_valid(&snapshot.safety, 5000u));
    TEST_CHECK(!amr_safety_status_valid(&snapshot.safety, 105000u));
    state_snapshot_init();
    state_snapshot_read(&snapshot);
    TEST_CHECK(!amr_safety_status_valid(&snapshot.safety, 5000u));
    TEST_BEGIN("Soft ESTOP appears in latch status, not physical DI");
    amr_safety_soft_estop();
    amr_safety_status_capture(0,0,true,6000,&s);
    TEST_CHECK(s.estop);TEST_EQ(s.di_bits,0);
    TEST_EQ(s.blocked_directions,255);
}
