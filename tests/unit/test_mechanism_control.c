/**
 * @file    test_mechanism_control.c
 * @brief   L3 机构运动环单测 —— 重点是**方向门控**。
 *
 * 为什么这一组必须存在：
 *   `amr_safety_dir_allowed()` 在 2026-10-08 之前**没有任何生产调用者**。
 *   限位"只禁该方向"这套语义被算出来、被测过（`test_safety_supervisor.c`），
 *   然后在控制链路上被丢掉了 —— 于是"举升到顶还继续顶"没有任何一层会拦。
 *   本文件断言的就是"它现在有人消费了"，且**消费得逐轴、可反向、可自行解除**。
 *
 * ⚠️ 本文件**不需要**假 CAN 总线：node3/4 在 `motor_device` 里被拒绝
 *    （`role_is_enabled`），所以 `amr_motor_set_target()` 在碰总线之前就返回
 *    `AMR_ERR_PARAM`。这恰好是本版机构链路的真实状态 —— 测试如实覆盖它，
 *    而不是先搭一个假象让"happy path"看起来通了。
 */
#include "amr_test.h"

#include "mechanism_control.h"
#include "motor_device.h"
#include "safety_supervisor.h"

#include <string.h>

/** 让安全表决放行（所有输入都无效）。 */
static void safety_all_ok(void)
{
    bool     in[AMR_SSRC_COUNT];
    unsigned i;

    for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
        in[i] = false;
    }
    (void)amr_safety_init();
    TEST_EQ(amr_safety_update(in), AMR_OK);
}

/** 只触发一个源（其余无效）。 */
static void safety_only(amr_safety_src_t src)
{
    bool     in[AMR_SSRC_COUNT];
    unsigned i;

    for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
        in[i] = (i == (unsigned)src);
    }
    (void)amr_safety_init();
    TEST_EQ(amr_safety_update(in), AMR_OK);
}

/** 参数：每驱动轴转 10 mm / 1000 mrad，上限 5 / 500。`lift_up` 决定极性。 */
static void params_ok(bool lift_up, bool arm_cw)
{
    amr_mech_params_t p;

    (void)memset(&p, 0, sizeof(p));
    p.lift_pos_is_up    = lift_up;
    p.arm_pos_is_cw     = arm_cw;
    p.lift_mm_per_rev   = 10;
    p.arm_mrad_per_rev  = 1000;
    p.lift_max_mm_s     = 5;
    p.arm_max_mrad_s    = 500;
    p.measured          = true;

    TEST_EQ(amr_mech_set_params(&p), AMR_OK);
}

static amr_mech_cmd_t mk(int32_t lift, int32_t arm)
{
    amr_mech_cmd_t c;

    c.lift_mm_s  = lift;
    c.arm_mrad_s = arm;
    c.enable     = true;
    return c;
}

/** 推进一拍（时间基由调用方给），返回状态。 */
static void step(const amr_mech_cmd_t *c, amr_time_us_t t, amr_mech_status_t *out)
{
    amr_mech_update(c, t);
    amr_mech_read_status(out);
}

void test_mechanism_control(void)
{
    amr_mech_status_t st;
    amr_time_us_t     t = 1000000u;

    amr_motor_init();

    /* ---------- 上电初值：参数不可信 ⇒ 必须拒绝 ---------- */
    TEST_BEGIN("上电即拒：参数未实测时报 PARAM，不许拿 0 值换算下发");
    {
        amr_mech_cmd_t c = mk(5, 100);

        (void)amr_safety_init();
        safety_all_ok();
        amr_mech_init();                      /* measured 保持 false */
        step(&c, t, &st);
        TEST_EQ((int)st.reason, (int)AMR_MECH_STOP_PARAM);
        TEST_CHECK(!st.active);
        TEST_EQ(st.cmds, 0);
    }

    /* ---------- 安全未放行 ---------- */
    TEST_BEGIN("急停：报 SAFETY（全局，不动任何轴）");
    {
        amr_mech_cmd_t c = mk(5, 100);

        safety_only(AMR_SSRC_ESTOP);
        params_ok(true, true);
        step(&c, t, &st);
        TEST_EQ((int)st.reason, (int)AMR_MECH_STOP_SAFETY);
        TEST_CHECK(!st.active);
    }

    /* ---------- 没有命令 ---------- */
    TEST_BEGIN("没有命令（cmd = NULL 或 enable = false）：报 NOCMD");
    {
        safety_all_ok();
        params_ok(true, true);
        amr_mech_update(NULL, t);
        amr_mech_read_status(&st);
        TEST_EQ((int)st.reason, (int)AMR_MECH_STOP_NO_CMD);

        {
            amr_mech_cmd_t c = mk(5, 100);

            c.enable = false;
            step(&c, t, &st);
            TEST_EQ((int)st.reason, (int)AMR_MECH_STOP_NO_CMD);
        }
    }

    /* ---------- 方向门控：核心用例 ① ---------- */
    TEST_BEGIN("举升上限位：**上升被砍掉、旋转照常推导**（逐轴，不连坐）");
    {
        amr_mech_cmd_t c = mk(5, 100);         /* 上升 + 正转 */

        safety_only(AMR_SSRC_LIMIT_LIFT_UP);
        params_ok(true, true);                 /* + 速度 = 上升 */
        step(&c, t, &st);

        /* 举升：方向 = UP，被限位禁止 ⇒ 目标被砍成 0 */
        TEST_EQ((int)st.dir[AMR_MECH_LIFT], (int)AMR_MOVE_LIFT_UP);
        TEST_EQ(st.drive[AMR_MECH_LIFT], 0);
        /* 旋转：没有被限位管，目标照常算出来（不是 0） */
        TEST_CHECK(st.drive[AMR_MECH_ROTATE] != 0);
        TEST_CHECK(!st.active);                /* 但下发失败 ⇒ 不算“在动” */
    }

    TEST_BEGIN("举升上限位：**下降不受影响**（否则到顶就永远下不来）");
    {
        amr_mech_cmd_t c = mk(-5, 0);          /* 下降 */

        safety_only(AMR_SSRC_LIMIT_LIFT_UP);
        params_ok(true, true);
        step(&c, t, &st);
        TEST_EQ((int)st.dir[AMR_MECH_LIFT], (int)AMR_MOVE_LIFT_DOWN);
        TEST_CHECK(st.drive[AMR_MECH_LIFT] != 0);   /* 门控放行 */
    }

    TEST_BEGIN("举升下限位：只禁下降");
    {
        amr_mech_cmd_t c = mk(-5, 0);

        safety_only(AMR_SSRC_LIMIT_LIFT_DOWN);
        params_ok(true, true);
        step(&c, t, &st);
        TEST_EQ(st.drive[AMR_MECH_LIFT], 0);

        c = mk(5, 0);
        step(&c, t, &st);
        TEST_CHECK(st.drive[AMR_MECH_LIFT] != 0);
    }

    /* ---------- 极性：这一组就是"填反了会怎样"的书面记录 ---------- */
    TEST_BEGIN("⚠️ 极性填反 ⇒ 门控整体反向（所以它必须是实测参数，不能猜）");
    {
        amr_mech_cmd_t c = mk(5, 0);           /* 我们的"上升" */

        safety_only(AMR_SSRC_LIMIT_LIFT_UP);
        params_ok(false, true);                /* ← 填反：+ 速度 = 下降 */
        step(&c, t, &st);

        /* 系统认为这是"下降" ⇒ 上限位管不着它 ⇒ 放行。
           于是"到顶还继续顶"回来了，而任何日志都显示一切正常。 */
        TEST_EQ((int)st.dir[AMR_MECH_LIFT], (int)AMR_MOVE_LIFT_DOWN);
        TEST_CHECK(st.drive[AMR_MECH_LIFT] != 0);

        /* 反过来，它会拦住真正的下降 —— 正是"能顶不能下来"那个现象 */
        c = mk(-5, 0);
        step(&c, t, &st);
        TEST_EQ((int)st.dir[AMR_MECH_LIFT], (int)AMR_MOVE_LIFT_UP);
        TEST_EQ(st.drive[AMR_MECH_LIFT], 0);
    }

    /* ---------- 限位不锁存：机构走开后立刻恢复 ---------- */
    TEST_BEGIN("限位解除后同一条命令立刻放行（限位不是故障，不锁存）");
    {
        amr_mech_cmd_t c = mk(5, 0);

        safety_only(AMR_SSRC_LIMIT_LIFT_UP);
        params_ok(true, true);
        step(&c, t, &st);
        TEST_EQ(st.drive[AMR_MECH_LIFT], 0);

        safety_all_ok();                       /* 机构离开限位 */
        step(&c, t, &st);
        TEST_CHECK(st.drive[AMR_MECH_LIFT] != 0);
    }

    /* ---------- 上限夹紧 ---------- */
    TEST_BEGIN("速度越上限：夹到上限后换算（5 mm/s × 60 × 17942 / 10 = 538260）");
    {
        amr_mech_cmd_t c = mk(100, 99999);     /* 都远超上限 */

        safety_all_ok();
        params_ok(true, true);
        step(&c, t, &st);
        TEST_EQ(st.drive[AMR_MECH_LIFT], 538260);
        /* 旋转：500 mrad/s × 60 × 17942 / 1000 = 538260 —— 同一个数不是巧合，
           两个轴的"每转物理量"在这里刻意取了同量级，方便一眼看出量纲对不对。 */
        TEST_EQ(st.drive[AMR_MECH_ROTATE], 538260);
    }

    /* ---------- 角色未支持：必须报 PARAM，不能报"总线忙" ---------- */
    TEST_BEGIN("链路已具备、但电机未使能 ⇒ 报 MOTOR（不是 PARAM，也不是 TXBUSY）");
    {
        amr_mech_cmd_t c = mk(5, 100);

        safety_all_ok();
        params_ok(true, true);
        step(&c, t, &st);
        /* 2026-10-08：机构角色放开 + 通道已读出 ⇒ 拒绝理由从
           "角色本版不支持"(PARAM) 升级为"还没到 READY"(MOTOR)。
           这条区分很重要：前者是**永远等不到**，后者是**等序列跑完就有**。 */
        TEST_EQ((int)st.reason, (int)AMR_MECH_STOP_NOT_READY);
        TEST_CHECK(!st.active);
        TEST_EQ(st.cmds, 0);
    }

    /* ---------- 参数校验 ---------- */
    TEST_BEGIN("set_params：声称已实测却给 0 值 ⇒ 拒绝");
    {
        amr_mech_params_t p;

        (void)memset(&p, 0, sizeof(p));
        p.measured = true;                     /* 但所有数值都是 0 */
        TEST_EQ(amr_mech_set_params(&p), AMR_ERR_PARAM);
        TEST_EQ(amr_mech_set_params(NULL), AMR_ERR_PARAM);
    }

    /* ---------- 停止原因短名 ---------- */
    TEST_BEGIN("停止原因短名：诊断行可读，未知值不崩");
    {
        TEST_CHECK(strcmp(amr_mech_stop_name(AMR_MECH_STOP_NONE), "RUN") == 0);
        TEST_CHECK(strcmp(amr_mech_stop_name(AMR_MECH_STOP_DIR), "DIR") == 0);
        TEST_CHECK(strcmp(amr_mech_stop_name(AMR_MECH_STOP_PARAM), "PARAM") == 0);
        TEST_CHECK(strcmp(amr_mech_stop_name((amr_mech_stop_t)99), "?") == 0);
    }
}
