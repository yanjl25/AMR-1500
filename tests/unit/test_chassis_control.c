/**
 * @file    test_chassis_control.c
 * @brief   底盘差速解算与里程计的单测。
 *
 * 这组测试盯着的是**台架上很难看见、却一定会在某次落地测试里冒出来的错**：
 *
 *   ① **符号取反的次数**。左轮前进 = 负、右轮前进 = 正（镜像安装，§6.3.6）。
 *      下发取反一次、回读也取反一次 —— 少一次，表现是"车往前走、里程计倒退"；
 *      多一次，表现是"发前进、车后退"。两者都不会报错，只会让人觉得"这车有毛病"。
 *
 *   ② **限幅是否等比**。各自截断时车照样能走、能转，只是**转弯半径悄悄变了** ——
 *      不量弧线就看不出来。
 *
 *   ③ **参数未实测时是否拒绝工作**。静默按 0 算会给出"看着像数的数"。
 *
 *   ④ **位置回绕**。驱动器位置是 int32 计数环，跨过回绕点若按有符号相减，
 *      会凭空产生一个巨大的跳变 —— 里程计会瞬间跑出几百米。
 *
 * 机械参数用**便于手算的整数**（轮半径 100 mm ⇒ 周长 628.3 mm），
 * 这样期望值可以写在断言里，而不是"跑出来的数就是对的"。
 */
#include "chassis_control.h"
#include "amr_test.h"

/* 便于手算的测试参数：r = 100 mm ⇒ 周长 628.3 mm；减速比 1:1；轮距 1000 mm。 */
#define TEST_RADIUS   100
#define TEST_TRACK    1000
#define ONE_REV       65536        /* 2^16 inc = 1 电机转 = 1 轮转 */

static void set_test_params(bool measured)
{
    amr_chassis_params_t p;

    p.wheel_radius = TEST_RADIUS;
    p.track_width  = TEST_TRACK;
    p.gear_num     = 1u;
    p.gear_den     = 1u;
    p.measured     = measured;

    TEST_EQ(amr_chassis_set_params(&p), AMR_OK);
}

/* ------------------------------------------------------------------ */

void test_chassis_control(void)
{
    cmd_chassis_t cmd;
    amr_chassis_odom_t odom;
    int32_t drive[AMR_CHASSIS_WHEELS];
    int32_t out[AMR_CHASSIS_WHEELS];
    int32_t pos[AMR_CHASSIS_WHEELS];

    amr_chassis_init();

    /* ---------- ③ 参数未实测：物理量接口必须**拒绝**，不是按 0 算 ---------- */
    TEST_BEGIN("机械参数未实测时，车速换算必须返回错误而不是给数");
    TEST_CHECK(!amr_chassis_params_ready());
    cmd.linear = 300;
    cmd.angular = 0;
    cmd.mode = CMD_MODE_VELOCITY;
    cmd.enable = true;
    TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_ERR_STATE);

    set_test_params(true);
    TEST_CHECK(amr_chassis_params_ready());

    /* ---------- ① 符号：前进 ⇒ 左负右正 ---------- */
    TEST_BEGIN("前进：左轮目标为负、右轮为正（镜像安装的符号约定）");
    TEST_EQ(amr_chassis_side_sign(AMR_CHASSIS_LEFT),  -1);
    TEST_EQ(amr_chassis_side_sign(AMR_CHASSIS_RIGHT), +1);

    cmd.linear = 200;
    cmd.angular = 0;
    TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_OK);
    TEST_CHECK(drive[AMR_CHASSIS_LEFT]  < 0);
    TEST_CHECK(drive[AMR_CHASSIS_RIGHT] > 0);
    /* 直行时两轮大小相等、方向相反（镜像） */
    TEST_EQ(drive[AMR_CHASSIS_LEFT], -drive[AMR_CHASSIS_RIGHT]);

    TEST_BEGIN("后退：与前进恰好反号");
    cmd.linear = -200;
    TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_OK);
    TEST_CHECK(drive[AMR_CHASSIS_LEFT]  > 0);
    TEST_CHECK(drive[AMR_CHASSIS_RIGHT] < 0);

    /* ---------- ±ω 的方向 ---------- */
    TEST_BEGIN("原地逆时针（ω>0）：**两台同号**，大小相等");
    /*
     * ⚠️ 这里断言的是**节点指令**（驱动器单位），不是车体坐标系里的速度 ——
     *    **两者的符号是相反的**，第一版就是在这里写错的：
     *      逆时针 ⇒ 左轮**向后退**；
     *      而左轮的约定是"**前进 = 负**" ⇒ 它的指令是**正**的。
     *    ⇒ 两台都是正值。
     *
     *    这也正是台架实测到的现象（can-protocol.md §6.3.6）：
     *    **两台同号 ⇒ 两轮同向 ⇒ 车原地转** ✓ 本用例与实测互为印证。
     */
    cmd.linear = 0;
    cmd.angular = 400;                       /* 0.4 rad/s */
    TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_OK);
    TEST_CHECK(drive[AMR_CHASSIS_LEFT]  > 0);
    TEST_CHECK(drive[AMR_CHASSIS_RIGHT] > 0);
    TEST_EQ(drive[AMR_CHASSIS_LEFT], drive[AMR_CHASSIS_RIGHT]);

    TEST_BEGIN("顺时针（ω<0）：与逆时针反号");
    {
        int32_t ccw[AMR_CHASSIS_WHEELS];
        int32_t cw[AMR_CHASSIS_WHEELS];

        cmd.angular = 400;
        (void)amr_chassis_twist_to_drive(&cmd, ccw);
        cmd.angular = -400;
        (void)amr_chassis_twist_to_drive(&cmd, cw);
        TEST_EQ(ccw[AMR_CHASSIS_LEFT],  -cw[AMR_CHASSIS_LEFT]);
        TEST_EQ(ccw[AMR_CHASSIS_RIGHT], -cw[AMR_CHASSIS_RIGHT]);
    }

    /* ---------- 整车限幅 ---------- */
    TEST_BEGIN("整车线速度超限时被夹到上限，且左右仍等比");
    cmd.linear = 100000;                     /* 远超 AMR_CHASSIS_MAX_LINEAR_MM_S */
    cmd.angular = 0;
    TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_OK);
    {
        cmd.linear = AMR_CHASSIS_MAX_LINEAR_MM_S;
        (void)amr_chassis_twist_to_drive(&cmd, out);
        TEST_EQ(drive[AMR_CHASSIS_LEFT],  out[AMR_CHASSIS_LEFT]);
        TEST_EQ(drive[AMR_CHASSIS_RIGHT], out[AMR_CHASSIS_RIGHT]);
    }

    /* ---------- ② 驱动器幅值限幅：必须**等比** ---------- */
    TEST_BEGIN("驱动器幅值限幅是等比缩放，不是各自截断（否则转弯半径会变）");
    /* 输入必须**真的超过**上界 —— 上界改成驱动器真实上限（87,394,476）之后，
       原来的 1,000,000 已经小于它、根本不会触发限幅。 */
    drive[AMR_CHASSIS_LEFT]  = 200000000;    /* 前进：左轮最终会变成很大的负值 */
    drive[AMR_CHASSIS_RIGHT] = 100000000;
    TEST_EQ(amr_chassis_set_drive(drive, out), AMR_OK);
    TEST_EQ(out[AMR_CHASSIS_LEFT],  -AMR_CHASSIS_DRIVE_LIMIT);
    TEST_EQ(out[AMR_CHASSIS_RIGHT],  AMR_CHASSIS_DRIVE_LIMIT / 2);
    /* 关键：**比值保持 2:1**（各自截断会得到 1:1，弧线就变了） */
    TEST_EQ(-out[AMR_CHASSIS_LEFT], 2 * out[AMR_CHASSIS_RIGHT]);

    TEST_BEGIN("未超限时原样通过（不会被缩放）");
    drive[AMR_CHASSIS_LEFT]  =  1000;
    drive[AMR_CHASSIS_RIGHT] = -2000;
    TEST_EQ(amr_chassis_set_drive(drive, out), AMR_OK);
    TEST_EQ(out[AMR_CHASSIS_LEFT],  -1000);   /* 左轮镜像取反 */
    TEST_EQ(out[AMR_CHASSIS_RIGHT], -2000);

    /* ---------- ②b 整车极限内不得被限幅（2026-10-08 台架回归） ---------- */
    TEST_BEGIN("整车极限内**不得被限幅**：曾经误把 717,088 当上限，车速被压到 28%");
    {
        amr_chassis_params_t p;

        p.wheel_radius = 100;
        p.track_width  = 785;
        p.gear_num     = 15u;
        p.gear_den     = 1u;
        p.measured     = true;
        TEST_EQ(amr_chassis_set_params(&p), AMR_OK);

        cmd.linear  = AMR_CHASSIS_MAX_LINEAR_MM_S;   /* 800 mm/s = 整车极限 */
        cmd.angular = 0;
        TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_OK);

        /* 800 mm/s ÷ 628.3 × 15 × 60 = 1146 电机转/分 ⇒ × 17,476 ≈ 2,003 万单位。
           ⚠️ 这个数**远大于**曾经被误用的 717,088 ⇒ 必须**原样通过**。
              若又被压到 717,088，车速就只有该有的 3.6%。 */
        TEST_CHECK(drive[AMR_CHASSIS_RIGHT] > 19000000);
        TEST_EQ(drive[AMR_CHASSIS_LEFT], -drive[AMR_CHASSIS_RIGHT]);

        /* 转弯时外侧更快，但仍在整车极限推出来的上界之内 ⇒ 同样不该被限幅 */
        cmd.linear  = AMR_CHASSIS_MAX_LINEAR_MM_S;
        cmd.angular = AMR_CHASSIS_MAX_ANGULAR_MRAD_S;
        TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_OK);
        TEST_CHECK(drive[AMR_CHASSIS_RIGHT] > 19000000);

        /* ⚠️ 本用例改了机械参数，**必须还原** ——
           否则后面的里程计用例会按这套参数算，得到一个"看着不像错"的错值
           （这次就栽在这里：odom.distance 对不上）。 */
        set_test_params(true);
    }

    /* ---------- ④ 里程计：符号只取反一次 ---------- */
    TEST_BEGIN("里程计：两轮都前进 ⇒ 两个转数都为正（符号不能反两次，也不能只反一次）");
    amr_chassis_odom_reset();
    pos[AMR_CHASSIS_LEFT]  = 0;
    pos[AMR_CHASSIS_RIGHT] = 0;
    amr_chassis_odom_update(pos, 0u);

    pos[AMR_CHASSIS_LEFT]  = -ONE_REV;       /* 左轮前进是**负**方向 */
    pos[AMR_CHASSIS_RIGHT] =  ONE_REV;       /* 右轮前进是**正**方向 */
    amr_chassis_odom_update(pos, 0u);

    amr_chassis_odom_read(&odom);
    TEST_EQ(odom.motor_rev_milli[AMR_CHASSIS_LEFT],   1000);   /* +1.000 转 */
    TEST_EQ(odom.motor_rev_milli[AMR_CHASSIS_RIGHT],  1000);
    TEST_CHECK(odom.distance_ready);
    TEST_CHECK(odom.turn_ready);

    /* 直行：距离 = 周长 ≈ 628.3 mm；转角 = 0 */
    TEST_BEGIN("里程计直行：距离≈周长、转角为 0");
    TEST_EQ(odom.distance, 628);
    TEST_EQ(odom.theta, 0);

    /* 原地逆时针：左轮后退、右轮前进 ⇒ 距离 0、转角为正 */
    TEST_BEGIN("里程计原地逆时针：距离为 0、转角为正");
    amr_chassis_odom_reset();
    pos[AMR_CHASSIS_LEFT]  = 0;
    pos[AMR_CHASSIS_RIGHT] = 0;
    amr_chassis_odom_update(pos, 0u);
    pos[AMR_CHASSIS_LEFT]  =  ONE_REV;       /* 左轮**后退**（前进为负） */
    pos[AMR_CHASSIS_RIGHT] =  ONE_REV;       /* 右轮**前进** */
    amr_chassis_odom_update(pos, 0u);
    amr_chassis_odom_read(&odom);
    TEST_EQ(odom.distance, 0);
    TEST_CHECK(odom.theta > 0);

    /* ---------- ④ 位置回绕 ---------- */
    TEST_BEGIN("位置跨过 int32 回绕点：只应看到一小步，不能出现巨大跳变");
    amr_chassis_odom_reset();
    pos[AMR_CHASSIS_LEFT]  = 0x7FFFFFF0;
    pos[AMR_CHASSIS_RIGHT] = 0x7FFFFFF0;
    amr_chassis_odom_update(pos, 0u);        /* 建基准 */
    pos[AMR_CHASSIS_LEFT]  = (int32_t)0x80000010u;   /* 越过回绕，+0x20 */
    pos[AMR_CHASSIS_RIGHT] = (int32_t)0x80000010u;
    amr_chassis_odom_update(pos, 0u);
    amr_chassis_odom_read(&odom);
    /* +0x20 inc 只有 32/65536 转，×1000 后仍是 0（取整）；关键是**不能是大幅值** */
    TEST_EQ(odom.motor_rev_milli[AMR_CHASSIS_LEFT],  0);
    TEST_EQ(odom.motor_rev_milli[AMR_CHASSIS_RIGHT], 0);

    /* ---------- 真实参数（2026-10-08 实测）：r=100、轮距=785、减速比=10 ----------
       ⚠️ 上一组用的是 1000 轮距的"好算"参数，**好算 ≠ 真实值能跑**。
          这一组把实测值钉进来：轮距 785 与 100/10 都不能整除，
          取整链路上任何一处用错单位（直径当半径、电机转当轮转）都会在这里露出来。 */
    TEST_BEGIN("真实参数（r=100, 轮距=785, 减速比=10）：直行、原地转、里程计");
    {
        amr_chassis_params_t p;

        p.wheel_radius = 100;   /* 轮半径 ← 直径 200 ÷ 2 */
        p.track_width  = 785;   /* 实测：两轮外侧面总宽 820 − 轮宽 35 */
        p.gear_num     = 10u;
        p.gear_den     = 1u;
        p.measured     = true;
        TEST_EQ(amr_chassis_set_params(&p), AMR_OK);
        TEST_CHECK(amr_chassis_params_ready());

        /* 直行：两侧大小相等、方向相反 */
        cmd.linear  = 200;
        cmd.angular = 0;
        TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_OK);
        TEST_CHECK(drive[AMR_CHASSIS_RIGHT] > 0);
        TEST_EQ(drive[AMR_CHASSIS_LEFT], -drive[AMR_CHASSIS_RIGHT]);

        /* 原地转：ω = +（逆时针 ⇒ 左轮后退、右轮前进）
           ⚠️ `out_drive` 是**驱动器单位、已过各自的符号表** ⇒ 两台读数**同号**才正确：
              左轮"后退" = 该驱动器的正向；右轮"前进" = 该驱动器的正向。
              若哪一天有人误删 `raw[i] *= side_sign[i]`，**直行照样对、转弯会退化成
              "两轮同向 = 平移"** —— 下面这两条就是钉它的。
           幅度验算：半量 = ω×轮距/2000 = 100×785/2000 = 39 mm/s（小于直行的 200） */
        {
            /* ⚠️ 比"幅度"要用**同一个轮子**：直行时左轮是**负**（镜像表使然）、
               转弯时左轮是**正** —— 直接比大小没有意义，那是在比符号不是在比快慢。
               右轮两侧都是正的，比它才是在比幅度。 */
            const int32_t drive_straight = drive[AMR_CHASSIS_RIGHT];

            cmd.linear  = 0;
            cmd.angular = 100;
            TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_OK);
            TEST_CHECK(drive[AMR_CHASSIS_LEFT]  > 0);
            TEST_CHECK(drive[AMR_CHASSIS_RIGHT] > 0);
            TEST_EQ(drive[AMR_CHASSIS_LEFT], drive[AMR_CHASSIS_RIGHT]);
            TEST_CHECK(drive[AMR_CHASSIS_RIGHT] < drive_straight);
        }

        /* 里程计 —— ⚠️ 喂进来的是**驱动器原始读数**，内部会再乘一次符号表，
              所以"挑哪个符号 = 做什么动作"与下发时是**同一套**：
                · 直行 {−, +}：左轮负 = 左前进；右轮正 = 右前进
                · 右轮后退 = 右轮的读数取负 ⇒ 右轮一转**反向**
              喂 ±655360 = 电机 10 转 = **轮 1 转** ⇒ 单侧弧长 2π×100 ≈ 628.3 mm */

        /* (1) 直行：两侧都前进 */
        amr_chassis_odom_reset();
        pos[AMR_CHASSIS_LEFT]  = 0;
        pos[AMR_CHASSIS_RIGHT] = 0;
        amr_chassis_odom_update(pos, 0u);            /* 首拍只建基准，不产生位移 */
        pos[AMR_CHASSIS_LEFT]  = -655360;
        pos[AMR_CHASSIS_RIGHT] =  655360;
        amr_chassis_odom_update(pos, 0u);

        amr_chassis_odom_read(&odom);
        TEST_CHECK(odom.distance_ready);
        TEST_CHECK(odom.turn_ready);
        TEST_EQ(odom.distance, 628);                 /* 2π × 100 = 628.3 mm */
        TEST_EQ(odom.theta, 0);                      /* 两侧一样 ⇒ 车体没转 */
        TEST_EQ(odom.motor_rev_milli[AMR_CHASSIS_LEFT],  10000);  /* 电机侧 10 转 */
        TEST_EQ(odom.motor_rev_milli[AMR_CHASSIS_RIGHT], 10000);

        /* (2) 单轮反向一转让车体绕中心转 —— 这一组**同时钉住符号表与轮距 785**：
              左轮完全不动，右轮**后退**转 1 转（读数由 0 走到 −655360）
              右侧弧长 = −628.3 mm
              车体位移 = (0 + (−628.3)) / 2 = −314.1 mm  ⇒ **−314**
              车体转角 = (−628.3 − 0) / 0.785 = −800.4 mrad ⇒ **−800**
              （换成任何别的轮距，−800 立刻对不上）
              ⚠️ 基准必须**从 0 起**：若拿上一拍的 {−655360, 655360} 当基准，
                 右轮从"前进 1 转"翻到"后退 1 转"实际走了 **2 转**，
                 数就会翻倍 —— 这不是实现错，是"人按 1 转算"错。 */
        amr_chassis_odom_reset();
        pos[AMR_CHASSIS_LEFT]  = 0;
        pos[AMR_CHASSIS_RIGHT] = 0;
        amr_chassis_odom_update(pos, 0u);            /* 首拍只建基准 */
        pos[AMR_CHASSIS_LEFT]  = 0;                  /* 左轮不动 */
        pos[AMR_CHASSIS_RIGHT] = -655360;            /* 右轮后退一转 */
        amr_chassis_odom_update(pos, 0u);

        amr_chassis_odom_read(&odom);
        TEST_EQ(odom.distance, -314);
        TEST_EQ(odom.theta, -800);
        TEST_EQ(odom.motor_rev_milli[AMR_CHASSIS_LEFT],      0);  /* 左轮这一拍没动 */
        TEST_EQ(odom.motor_rev_milli[AMR_CHASSIS_RIGHT], -10000); /* 右轮后退 10 转 */
    }

    /* ---------- 轮距未量到：只禁"转弯"，不禁"直行" ---------- */
    TEST_BEGIN("轮距未量到（=0）：直行照常放行、转弯明确拒绝");
    {
        amr_chassis_params_t p;

        p.wheel_radius = TEST_RADIUS;
        p.track_width  = 0;                  /* 尚未量到 —— **合法值** */
        p.gear_num     = 1u;
        p.gear_den     = 1u;
        p.measured     = true;

        TEST_EQ(amr_chassis_set_params(&p), AMR_OK);
        TEST_CHECK(amr_chassis_params_ready());

        /* 直行不需要轮距 ⇒ 必须放行（否则本可以先做的台架直行测试被白白挡掉） */
        cmd.linear  = 200;
        cmd.angular = 0;
        TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_OK);
        TEST_CHECK(drive[AMR_CHASSIS_LEFT]  < 0);
        TEST_CHECK(drive[AMR_CHASSIS_RIGHT] > 0);

        /* 转弯必须拒绝 —— 而且**线速度为 0 的原地转也要拒**：
           拿 0 当轮距算出来的两侧速差是 0，看着"在转"、其实两轮同速。 */
        cmd.linear  = 0;
        cmd.angular = 100;
        TEST_EQ(amr_chassis_twist_to_drive(&cmd, drive), AMR_ERR_STATE);

        /* 里程计：距离有效、转角无效 */
        amr_chassis_odom_reset();
        pos[AMR_CHASSIS_LEFT]  = 0;
        pos[AMR_CHASSIS_RIGHT] = 0;
        amr_chassis_odom_update(pos, 0u);
        pos[AMR_CHASSIS_LEFT]  = -ONE_REV;
        pos[AMR_CHASSIS_RIGHT] =  ONE_REV;
        amr_chassis_odom_update(pos, 0u);
        amr_chassis_odom_read(&odom);
        TEST_CHECK(odom.distance_ready);
        TEST_CHECK(!odom.turn_ready);
        TEST_EQ(odom.distance, 628);         /* 距离照常有值 */
    }

    /* ---------- 参数未实测：转数仍然可用 ---------- */
    TEST_BEGIN("参数未实测时：距离/转角都不产出，但转数照常");
    set_test_params(false);
    amr_chassis_odom_reset();
    pos[AMR_CHASSIS_LEFT]  = 0;
    pos[AMR_CHASSIS_RIGHT] = 0;
    amr_chassis_odom_update(pos, 0u);
    pos[AMR_CHASSIS_LEFT]  = -2 * ONE_REV;
    pos[AMR_CHASSIS_RIGHT] =  2 * ONE_REV;
    amr_chassis_odom_update(pos, 0u);
    amr_chassis_odom_read(&odom);
    TEST_CHECK(!odom.distance_ready);
    TEST_CHECK(!odom.turn_ready);
    TEST_EQ(odom.motor_rev_milli[AMR_CHASSIS_LEFT],  2000);
    TEST_EQ(odom.motor_rev_milli[AMR_CHASSIS_RIGHT], 2000);
}
