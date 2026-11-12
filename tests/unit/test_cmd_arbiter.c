/**
 * @file    test_cmd_arbiter.c
 * @brief   L3 命令平滑（变化率限制）单测。
 *
 * 这一层为什么必须靠断言而不是台架：
 *   **做得太松等于没做、太紧会让车"踩不动"**，而两种在台架上
 *   都只表现为"有点怪"，看不出是参数还是 bug。这里把每一拍的步长
 *   算成**确定的数**钉住，于是"2.5 mm/s 每拍"这件事在 PC 上就成立了。
 *
 * 采样率约定：控制环 5 ms ⇒ 本文件全部按 5 ms 推进。
 *   加速 500 mm/s² ⇒ 每拍 2.5 mm/s；
 *   减速 500 mm/s² ⇒ 每拍 2.5 mm/s；
 *   角加速 1000 mrad/s² ⇒ 每拍 5 mrad/s。
 */
#include "amr_test.h"

#include "cmd_arbiter.h"
#include "cmd_snapshot.h"

/** 控制环周期（µs）。 */
#define TICK          5000u

void test_cmd_arbiter(void)
{
    amr_mm_t      v;
    amr_mrad_t    w;
    amr_time_us_t t;

    /* ---------- 起步：第一拍是"被夹紧的 dt"，不是一步到位 ---------- */
    TEST_BEGIN("从静止起步：第一拍走 a × DT_MAX = 25 mm/s，而不是直接到 800");
    amr_arbiter_init();
    t = 1000000u;                 /* 上电后 1 s：时间基 0 ⇒ 首拍 dt 会被夹到 50 ms */
    v = 800;
    w = 0;
    amr_arbiter_apply(t, &v, &w);
    TEST_EQ(v, 25);
    TEST_EQ(w, 0);

    /* ---------- 之后每拍 2.5 mm/s ---------- */
    {
        unsigned i;

        t += TICK;
        v = 800;
        amr_arbiter_apply(t, &v, &w);
        TEST_EQ(v, 27);           /* 25 + 2.5 = 27.5 ⇒ 取整 27 */

        for (i = 0u; i < 19u; i++) {
            t += TICK;
            v = 800;
            amr_arbiter_apply(t, &v, &w);
        }
        TEST_EQ(v, 75);           /* 25 + 20 × 2.5 = 75，精确 */
    }

    /* ---------- 追平目标：1.6 s 到 800，且**不超过**目标 ---------- */
    TEST_BEGIN("追平：310 拍后精确到 800，且全程不超过目标（不会过冲）");
    {
        unsigned i;
        int32_t    max_seen = v;

        for (i = 0u; i < 289u; i++) {         /* 自 75 起共 290 拍 */
            t += TICK;
            v = 800;
            amr_arbiter_apply(t, &v, &w);
            if (v > max_seen) {
                max_seen = v;
            }
        }
        TEST_EQ(v, 797);                      /* 第 309 拍：仍未到 */
        TEST_CHECK(max_seen <= 800);

        t += TICK;
        v = 800;
        amr_arbiter_apply(t, &v, &w);
        TEST_EQ(v, 800);                      /* 第 310 拍：精确追平 */
    }

    /* ---------- 目标持平：输出稳住，不会继续爬 ---------- */
    TEST_BEGIN("目标不再增长时输出稳住（不是每拍都往前挪一点）");
    {
        unsigned i;

        for (i = 0u; i < 50u; i++) {
            t += TICK;
            v = 800;
            amr_arbiter_apply(t, &v, &w);
            TEST_EQ(v, 800);
        }
    }

    /* ---------- dt 夹紧：任务被拖长也不许放出大台阶 ---------- */
    TEST_BEGIN("单拍跨 500 ms：按 50 ms 上限算 ⇒ 只走 25 mm/s");
    t += 500000u;
    v = 0;                                  /* 目标 0 ⇒ 走减速斜率 500 mm/s² */
    amr_arbiter_apply(t, &v, &w);
    TEST_EQ(v, 775);                        /* 800 − 500 × 0.05 = 775，精确 */
    TEST_CHECK(v > 400);                    /* ⇐ 夹紧生效的直接证据 */

    /* ---------- 正常减速：每5ms下降2.5mm/s ---------- */
    TEST_BEGIN("减速 500 mm/s²：从 775 起150拍到400，310拍到0");
    {
        unsigned i;

        for (i = 0u; i < 150u; i++) {        /* 775 − 150 × 2.5 = 400 */
            t += TICK;
            v = 0;
            amr_arbiter_apply(t, &v, &w);
        }
        TEST_EQ(v, 400);

        for (i = 0u; i < 160u; i++) {        /* 共310拍：775 − 775 = 0 */
            t += TICK;
            v = 0;
            amr_arbiter_apply(t, &v, &w);
        }
        TEST_EQ(v, 0);
    }

    /* ---------- 零目标从零起步：不许蠕动 ---------- */
    TEST_BEGIN("零目标 + 零当前值：输出恒为 0（无蠕动）");
    {
        unsigned i;

        for (i = 0u; i < 100u; i++) {
            t += TICK;
            v = 0;
            w = 0;
            amr_arbiter_apply(t, &v, &w);
            TEST_EQ(v, 0);
            TEST_EQ(w, 0);
        }
    }

    /* ---------- 反向：穿过 0，不跳变 ---------- */
    TEST_BEGIN("从 +800 反向到 −800：经 0 平滑穿过，1.6 s 后换向");
    {
        unsigned i;

        for (i = 0u; i < 320u; i++) {        /* 先把当前值拉回 0 */
            t += TICK;
            v = 0;
            amr_arbiter_apply(t, &v, &w);
        }
        for (i = 0u; i < 320u; i++) {        /* 再朝 +800 爬满 */
            t += TICK;
            v = 800;
            amr_arbiter_apply(t, &v, &w);
        }
        TEST_EQ(v, 800);

        for (i = 0u; i < 319u; i++) {
            t += TICK;
            v = -800;
            amr_arbiter_apply(t, &v, &w);
            TEST_CHECK(v > -800);            /* 全程留在两端之间 */
        }
        TEST_CHECK(v > 0);                   /* 第 319 拍：还没过 0 */

        t += TICK;
        v = -800;
        amr_arbiter_apply(t, &v, &w);
        TEST_CHECK(v <= 0);                  /* 第 320 拍：已换向（穿过 0） */
    }

    /* ---------- 停车复位：下一拍从静止起步 ---------- */
    TEST_BEGIN("停车复位：复位后不会从旧速度起步（否则起步会带冲击）");
    {
        amr_arbiter_reset();
        t += TICK;
        v = 800;
        amr_arbiter_apply(t, &v, &w);
        TEST_EQ(v, 2);                       /* 0 + 2.5 ⇒ 2，而不是 802 */
        TEST_CHECK(v < 10);
    }

    /* ---------- 角速度：同一套逻辑，另一组斜率 ---------- */
    TEST_BEGIN("角速度：1000 mrad/s² ⇒ 每拍 5 mrad/s，400 拍到 2000");
    {
        unsigned i;

        amr_arbiter_init();
        t += TICK;
        v = 0;
        w = 2000;

        amr_arbiter_apply(t, &v, &w);
        TEST_EQ(w, 50);                      /* 首拍按 50 ms 上限：1000 mrad/s² × 0.05 s = 50 */

        for (i = 0u; i < 399u; i++) {
            t += TICK;
            v = 0;
            w = 2000;
            amr_arbiter_apply(t, &v, &w);
        }
        TEST_EQ(w, 2000);                    /* 400 拍（2 s）精确到 2000 */
        TEST_EQ(v, 0);
    }
    TEST_BEGIN("Single native zero completes +/-2m/s ramp in 4s without a TTL step");
    for(int sign=-1;sign<=1;sign+=2){
        cmd_snapshot_t cmd;
        cmd_chassis_t zero={.mode=CMD_MODE_VELOCITY,.enable=true};
        cmd_snapshot_init();amr_arbiter_init();t=0;
        for(unsigned i=0;i<800;i++){
            t+=TICK;v=sign*2000;w=0;amr_arbiter_apply(t,&v,&w);
        }
        TEST_EQ(v,sign*2000);
        TEST_EQ(cmd_snapshot_write_received_chassis(&zero,1,t,500000),AMR_OK);
        for(unsigned i=1;i<=800;i++){
            t+=TICK;TEST_CHECK(cmd_snapshot_read_valid(&cmd,t));
            v=cmd.chassis.linear;w=cmd.chassis.angular;amr_arbiter_apply(t,&v,&w);
            if(i==100){TEST_EQ(v,sign*1750);}
            if(i==600){TEST_EQ(v,sign*500);}
        }
        TEST_EQ(v,0);
    }
}
