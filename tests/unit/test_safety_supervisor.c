/**
 * @file    test_safety_supervisor.c
 * @brief   安全表决与故障锁存的单测。
 *
 * 这组测试针对的是**分级语义**：急停/防撞锁存、限位只锁方向。两者混同
 * 会各自产生一类危险 ——
 *   · 限位也锁存  -> 举升到顶就永远下不来，机构被卡死在危险位置；
 *   · 急停只锁方向 -> 急停松开后车立刻又能动，锁存形同虚设。
 * 两种错法在板子上都表现为"偶尔不对劲"，只有把状态机灌出来才能确定覆盖。
 */
#include "safety_supervisor.h"
#include "amr_test.h"

static bool in[AMR_SSRC_COUNT];

/* 只让 src 有效，其余全无效，提交一次。 */
static void set_only(amr_safety_src_t src)
{
    unsigned i;

    for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
        in[i] = false;
    }
    in[src] = true;
    (void)amr_safety_update(in);
}

/* 全部无效，提交一次（模拟所有安全输入都恢复）。 */
static void set_none(void)
{
    unsigned i;

    for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
        in[i] = false;
    }
    (void)amr_safety_update(in);
}

/* 所有运动方向是否都允许。 */
static bool all_dirs_allowed(void)
{
    unsigned d;

    for (d = 0u; d < (unsigned)AMR_MOVE_COUNT; d++) {
        if (!amr_safety_dir_allowed((amr_move_dir_t)d)) {
            return false;
        }
    }
    return true;
}

void test_safety_supervisor(void)
{
    /* ---------- 启动：没读到输入之前不允许运动 ---------- */
    TEST_BEGIN("尚未收到任何表决输入时不允许运动（上电即动是危险的）");
    amr_safety_init();
    TEST_CHECK(!amr_safety_motion_enabled());
    TEST_CHECK(!amr_safety_dir_allowed(AMR_MOVE_CHASSIS_FWD));

    TEST_BEGIN("收到一次全无效的表决后才放行");
    set_none();
    TEST_CHECK(amr_safety_motion_enabled());
    TEST_CHECK(all_dirs_allowed());

    /* ---------- 锁存组：急停 ---------- */
    TEST_BEGIN("急停有效 -> 全部方向禁止 + 置故障位");
    amr_safety_init();
    set_only(AMR_SSRC_ESTOP);
    TEST_CHECK(!amr_safety_motion_enabled());
    TEST_CHECK(!all_dirs_allowed());
    TEST_EQ(amr_safety_faults(), FAULT_BIT_ESTOP);

    TEST_BEGIN("急停信号消失后**仍然**禁止（这就是锁存）");
    set_none();
    TEST_CHECK(!amr_safety_motion_enabled());
    TEST_EQ(amr_safety_faults(), FAULT_BIT_ESTOP);

    TEST_BEGIN("急停仍有效时拒绝清除锁存");
    set_only(AMR_SSRC_ESTOP);
    TEST_EQ(amr_safety_clear(FAULT_BIT_ESTOP), AMR_ERR_STATE);
    TEST_CHECK(!amr_safety_motion_enabled());

    TEST_BEGIN("急停解除后可以清除，清除后恢复");
    set_none();
    TEST_EQ(amr_safety_clear(FAULT_BIT_ESTOP), AMR_OK);
    TEST_CHECK(amr_safety_motion_enabled());
    TEST_EQ(amr_safety_faults(), FAULT_BIT_NONE);

    /* ---------- 锁存组：防撞条 ---------- */
    TEST_BEGIN("前防撞条：锁存 + 全方向禁止");
    amr_safety_init();
    set_only(AMR_SSRC_BUMPER_FRONT);
    TEST_EQ(amr_safety_faults(), FAULT_BIT_BUMPER_FRONT);
    set_none();
    TEST_CHECK(!amr_safety_motion_enabled());          /* 锁存 */
    TEST_EQ(amr_safety_clear(FAULT_BIT_BUMPER_FRONT), AMR_OK);
    TEST_CHECK(amr_safety_motion_enabled());

    TEST_BEGIN("后防撞条：与前者独立，清除其一不影响其二");
    amr_safety_init();
    in[AMR_SSRC_BUMPER_FRONT] = true;
    in[AMR_SSRC_BUMPER_REAR]  = true;
    (void)amr_safety_update(in);
    set_none();
    TEST_EQ(amr_safety_faults(), (fault_bitmap_t)(FAULT_BIT_BUMPER_FRONT |
                                                  FAULT_BIT_BUMPER_REAR));
    TEST_EQ(amr_safety_clear(FAULT_BIT_BUMPER_FRONT), AMR_OK);
    TEST_CHECK(!amr_safety_motion_enabled());          /* 后防撞仍锁存 */
    TEST_EQ(amr_safety_faults(), FAULT_BIT_BUMPER_REAR);
    TEST_EQ(amr_safety_clear(FAULT_BIT_BUMPER_REAR), AMR_OK);
    TEST_CHECK(amr_safety_motion_enabled());

    /* ---------- 方向组：限位 ---------- */
    TEST_BEGIN("举升上限位：只禁上升，下降与底盘不受影响");
    amr_safety_init();
    set_none();
    set_only(AMR_SSRC_LIMIT_LIFT_UP);
    TEST_CHECK(!amr_safety_dir_allowed(AMR_MOVE_LIFT_UP));
    TEST_CHECK(amr_safety_dir_allowed(AMR_MOVE_LIFT_DOWN));
    TEST_CHECK(amr_safety_dir_allowed(AMR_MOVE_CHASSIS_FWD));
    TEST_CHECK(amr_safety_motion_enabled());           /* 限位不是故障 */

    TEST_BEGIN("举升上限位不得进故障位域（正常到限不是故障）");
    TEST_EQ(amr_safety_faults(), FAULT_BIT_NONE);

    TEST_BEGIN("举升上限位**不锁存**：机构离开后立刻恢复（否则永远下不来）");
    set_none();
    TEST_CHECK(amr_safety_dir_allowed(AMR_MOVE_LIFT_UP));
    TEST_CHECK(!amr_safety_src_active(AMR_SSRC_LIMIT_LIFT_UP));

    TEST_BEGIN("举升下限位：只禁下降");
    amr_safety_init();
    set_only(AMR_SSRC_LIMIT_LIFT_DOWN);
    TEST_CHECK(!amr_safety_dir_allowed(AMR_MOVE_LIFT_DOWN));
    TEST_CHECK(amr_safety_dir_allowed(AMR_MOVE_LIFT_UP));

    TEST_BEGIN("机构旋转限位：两个方向互相独立");
    amr_safety_init();
    set_only(AMR_SSRC_LIMIT_ARM_CW);
    TEST_CHECK(!amr_safety_dir_allowed(AMR_MOVE_ARM_CW));
    TEST_CHECK(amr_safety_dir_allowed(AMR_MOVE_ARM_CCW));
    set_only(AMR_SSRC_LIMIT_ARM_CCW);
    TEST_CHECK(amr_safety_dir_allowed(AMR_MOVE_ARM_CW));
    TEST_CHECK(!amr_safety_dir_allowed(AMR_MOVE_ARM_CCW));

    /* ---------- 两级叠加 ---------- */
    TEST_BEGIN("急停 + 限位同时存在：锁存优先，全部禁止");
    amr_safety_init();
    in[AMR_SSRC_ESTOP]         = true;
    in[AMR_SSRC_LIMIT_LIFT_UP] = true;
    (void)amr_safety_update(in);
    TEST_CHECK(!all_dirs_allowed());
    set_only(AMR_SSRC_LIMIT_LIFT_UP);      /* 急停松开了 */
    TEST_CHECK(!amr_safety_motion_enabled());   /* 但锁存还在 */
    TEST_CHECK(!amr_safety_dir_allowed(AMR_MOVE_LIFT_DOWN));

    /* ---------- 入参与边界 ---------- */
    TEST_BEGIN("入参校验");
    TEST_EQ(amr_safety_update(NULL), AMR_ERR_PARAM);
    TEST_EQ(amr_safety_clear(FAULT_BIT_NONE), AMR_ERR_PARAM);
    TEST_CHECK(!amr_safety_dir_allowed((amr_move_dir_t)AMR_MOVE_COUNT));
    TEST_CHECK(!amr_safety_dir_allowed((amr_move_dir_t)99));

    TEST_BEGIN("清除与本模块无关的位：静默忽略，不影响自己的锁存");
    amr_safety_init();
    set_only(AMR_SSRC_ESTOP);
    set_none();
    TEST_EQ(amr_safety_clear(FAULT_BIT_CAN_BUSOFF), AMR_OK);
    TEST_EQ(amr_safety_faults(), FAULT_BIT_ESTOP);      /* 仍然锁存 */

    TEST_BEGIN("owned_mask 包含DI锁存与BMS失联锁存");
    TEST_EQ(amr_safety_owned_mask(),
            (fault_bitmap_t)(FAULT_BIT_ESTOP | FAULT_BIT_BUMPER_FRONT |
                             FAULT_BIT_BUMPER_REAR | FAULT_BIT_BMS_OFFLINE | FAULT_BIT_BMS_LOW_SOC | FAULT_BIT_SOFT_ESTOP));

    TEST_BEGIN("Soft ESTOP latches all directions without forging DI, survives updates and duplicates");
    amr_safety_init();set_none();amr_safety_soft_estop();
    TEST_EQ(amr_safety_faults(),FAULT_BIT_SOFT_ESTOP);
    TEST_CHECK(!amr_safety_motion_enabled() && !all_dirs_allowed());
    TEST_CHECK(!amr_safety_src_active(AMR_SSRC_ESTOP));
    const uint32_t generation=amr_safety_fault_generation();
    set_none();amr_safety_soft_estop();
    TEST_EQ(amr_safety_faults(),FAULT_BIT_SOFT_ESTOP);
    TEST_CHECK(amr_safety_fault_generation()!=generation);
    set_only(AMR_SSRC_ESTOP);
    TEST_EQ(amr_safety_clear(FAULT_BIT_ESTOP|FAULT_BIT_SOFT_ESTOP),AMR_ERR_STATE);
    TEST_CHECK(amr_safety_faults()&FAULT_BIT_SOFT_ESTOP);
    set_none();TEST_EQ(amr_safety_clear(FAULT_BIT_ESTOP|FAULT_BIT_SOFT_ESTOP),AMR_OK);
    TEST_CHECK(amr_safety_motion_enabled());

    TEST_BEGIN("重新 init 后回到未收到输入的状态");
    amr_safety_init();
    TEST_CHECK(!amr_safety_motion_enabled());
    TEST_EQ(amr_safety_faults(), FAULT_BIT_NONE);
}
