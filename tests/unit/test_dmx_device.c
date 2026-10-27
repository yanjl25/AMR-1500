/**
 * @file    test_dmx_device.c
 * @brief   L2 dmx_device 单测 —— 组帧、通道映射、RGB→RGBW、灯效、优先级。
 *
 * 全部用例都不依赖硬件：`build_frame` 是纯函数（显式吃 now），
 * 所以"呼吸/闪烁在某一时刻到底多亮"是可以断言的，而不是靠肉眼。
 */
#include "amr_test.h"
#include "dmx_device.h"

#include <string.h>

/* ---- 工具 ---- */

static void scene_set(amr_dmx_scene_t *s, unsigned lamp,
                      int r, int g, int b, amr_dmx_mode_t m, int hz)
{
    s->lamp[lamp].r      = (uint8_t)r;
    s->lamp[lamp].g      = (uint8_t)g;
    s->lamp[lamp].b      = (uint8_t)b;
    s->lamp[lamp].mode   = m;
    s->lamp[lamp].freq_hz = (uint8_t)hz;
}

void test_dmx_device(void)
{
    amr_dmx_cfg_t  cfg;
    amr_dmx_scene_t s;
    amr_dmx_scene_t got;
    uint8_t        f[AMR_DMX_FRAME_LEN];
    unsigned       len = 0u;

    /* ---------- 默认配置 ---------- */
    TEST_BEGIN("默认配置：上板实测映射（**下标=物理位置**，值=通道号）+ W 分离法");
    amr_dmx_default_cfg(&cfg);
    /* 2026-10-10 **定位帧**实测（每档只亮一条，不解读颜色）：
       通道 1~4→右前、5~8→左前、9~12→左后、13~16→右后。
       ⇒ 灯位下标（物理位置）与通道顺序**不一致**，必须按下表填。
       这条断言的意义就在"不一致"上：谁要是把下标当成通道偏移用，立刻失败。
       ✅ 与此前"流水灯"那轮的独立观察完全一致（两轮方法不同、结论相同）。 */
    TEST_EQ(cfg.start_ch[AMR_DMX_LAMP_LF], 5);
    TEST_EQ(cfg.start_ch[AMR_DMX_LAMP_RF], 1);
    TEST_EQ(cfg.start_ch[AMR_DMX_LAMP_LR], 9);
    TEST_EQ(cfg.start_ch[AMR_DMX_LAMP_RR], 13);
    TEST_EQ(cfg.w_strategy, AMR_DMX_W_SPLIT);
    TEST_EQ(cfg.ch_order, AMR_DMX_CH_RWBG);

    /* ---------- 场景构造便捷接口 ---------- */
    TEST_BEGIN("便捷接口：scene_clear / set_lamp / set_all");
    {
        amr_dmx_scene_t c;

        amr_dmx_scene_clear(&c);
        for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
            TEST_EQ(c.lamp[i].mode, AMR_DMX_MODE_OFF);
            TEST_EQ(c.lamp[i].r, 0);
            TEST_EQ(c.lamp[i].g, 0);
            TEST_EQ(c.lamp[i].b, 0);
        }

        amr_dmx_scene_set_lamp(&c, AMR_DMX_LAMP_LF, 10, 20, 30, AMR_DMX_MODE_ON, 0);
        TEST_EQ(c.lamp[AMR_DMX_LAMP_LF].r, 10);
        TEST_EQ(c.lamp[AMR_DMX_LAMP_LF].g, 20);
        TEST_EQ(c.lamp[AMR_DMX_LAMP_LF].b, 30);
        TEST_EQ(c.lamp[AMR_DMX_LAMP_LF].mode, AMR_DMX_MODE_ON);
        /* 其他灯位不受影响 */
        TEST_EQ(c.lamp[AMR_DMX_LAMP_RF].mode, AMR_DMX_MODE_OFF);
        /* 越界静默忽略，不崩不写 */
        amr_dmx_scene_set_lamp(&c, AMR_DMX_LAMPS, 255, 255, 255, AMR_DMX_MODE_ON, 0);
        amr_dmx_scene_set_lamp(&c, 99u, 255, 255, 255, AMR_DMX_MODE_ON, 0);

        amr_dmx_scene_set_all(&c, 1, 2, 3, AMR_DMX_MODE_BLINK, 5);
        for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
            TEST_EQ(c.lamp[i].r, 1);
            TEST_EQ(c.lamp[i].g, 2);
            TEST_EQ(c.lamp[i].b, 3);
            TEST_EQ(c.lamp[i].mode, AMR_DMX_MODE_BLINK);
            TEST_EQ(c.lamp[i].freq_hz, 5);
        }
    }

    /* ↓↓↓ 以下用例测的是**通道映射逻辑本身**，与实测配置无关 ↓↓↓
       所以这里显式摆一份最直观的 1/5/9/13，让"灯 N 落在通道 4N+1~4N+4"
       一眼可验；不跟着默认配置走，实车接线一变这些断言也不用改。 */
    for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
        cfg.start_ch[i] = (uint16_t)(1u + i * 4u);
    }
    /* 同理把通道顺序也摆成直观的 RGBW，让下面每条断言都能按
       "通道1=R、2=G、3=B、4=W" 直读；实测顺序（WGBR）单独一条用例测。 */
    cfg.ch_order = AMR_DMX_CH_RGBW;

    /* ---------- 组帧骨架 ---------- */
    TEST_BEGIN("组帧：Start Code=0x00、帧长按需+余量、帧内未用通道为 0");
    (void)memset(&s, 0, sizeof(s));
    for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
        s.lamp[i].mode = AMR_DMX_MODE_OFF;
    }
    scene_set(&s, 0, 255, 0, 0, AMR_DMX_MODE_ON, 0);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u, f, sizeof(f), &len), AMR_OK);
    TEST_EQ(len, 33);                         /* 最大用 16 + 余量 16 + StartCode */
    TEST_EQ(f[0], 0x00);                      /* Start Code */
    TEST_EQ(f[1], 255);                       /* 灯0 R 在通道1 */
    TEST_EQ(f[2], 0);
    /* 灯1~3 全灭 ⇒ 通道 5..16 应为 0 */
    TEST_EQ(f[5], 0);
    TEST_EQ(f[13], 0);
    TEST_EQ(f[len - 1u], 0);                  /* 帧内最后一字节也是 0 */

    /* ---------- 通道映射：每个灯位落在自己的 4 通道 ---------- */
    TEST_BEGIN("通道映射：灯1 落在 5~8、灯2 落 9~12、灯3 落 13~16");
    (void)memset(&s, 0, sizeof(s));
    for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
        s.lamp[i].mode = AMR_DMX_MODE_OFF;
    }
    scene_set(&s, 1, 0, 255, 0, AMR_DMX_MODE_ON, 0);   /* 灯1 绿 */
    scene_set(&s, 2, 0, 0, 255, AMR_DMX_MODE_ON, 0);   /* 灯2 蓝 */
    scene_set(&s, 3, 255, 255, 0, AMR_DMX_MODE_ON, 0); /* 灯3 黄 */
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u, f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 0);     /* 灯0 灭 */
    TEST_EQ(f[5], 0);     /* 灯1 R */
    TEST_EQ(f[6], 255);   /* 灯1 G */
    TEST_EQ(f[9], 0);
    TEST_EQ(f[11], 255);  /* 灯2 B */
    TEST_EQ(f[13], 255);  /* 灯3 R */
    TEST_EQ(f[14], 255);  /* 灯3 G */
    TEST_EQ(f[17], 0);    /* 通道 16 之后不动 */

    /* ---------- RGB→RGBW：两种策略 ---------- */
    TEST_BEGIN("RGB→RGBW 分离法：纯白变 W=255/RGB=0（真白光，不费 RGB）");
    (void)memset(&s, 0, sizeof(s));
    for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
        s.lamp[i].mode = AMR_DMX_MODE_OFF;
    }
    scene_set(&s, 0, 255, 255, 255, AMR_DMX_MODE_ON, 0);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u, f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 0);       /* R */
    TEST_EQ(f[2], 0);       /* G */
    TEST_EQ(f[3], 0);       /* B */
    TEST_EQ(f[4], 255);     /* W */

    TEST_BEGIN("RGB→RGBW 分离法：混色按 min 拆分（255,128,64 → 191/64/0 + W64）");
    scene_set(&s, 0, 255, 128, 64, AMR_DMX_MODE_ON, 0);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u, f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 191);
    TEST_EQ(f[2], 64);
    TEST_EQ(f[3], 0);
    TEST_EQ(f[4], 64);

    TEST_BEGIN("RGB→RGBW 直接法：W 恒 0，颜色 1:1 复现上位机配置");
    cfg.w_strategy = AMR_DMX_W_DIRECT;
    scene_set(&s, 0, 255, 128, 64, AMR_DMX_MODE_ON, 0);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u, f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 255);
    TEST_EQ(f[2], 128);
    TEST_EQ(f[3], 64);
    TEST_EQ(f[4], 0);
    cfg.w_strategy = AMR_DMX_W_SPLIT;      /* 复位 */

    /* ---------- 通道顺序（本车实测 R,W,G,B） ---------- */
    TEST_BEGIN("通道顺序 RWBG（实测）：红⇒槽1、白⇒槽2、绿⇒槽3、蓝⇒槽4");
    {
        /* 这条锁的是 2026-10-10 **三轮交叉验证**的最终结论：槽位顺序 R,W,G,B。
           ⚠️ 曾误判为 GRBW：单通道自检的解读依赖 start_ch，而当时 start_ch
              误设成 LF=1（实际 LF=5），于是把槽位读错了位。位置与槽位两个
              未知量必须先用定位帧定住一个，再用它解读另一个。
              三个历史值 RGBW/WGBR/GRBW 保留仅为可回溯，勿再当实测。 */
        amr_dmx_cfg_t rwbg;
        unsigned      k;

        amr_dmx_default_cfg(&rwbg);
        TEST_EQ(rwbg.ch_order, AMR_DMX_CH_RWBG);
        /* 默认 start_ch 是实测映射，会让"通道 1~4"落在别的灯位上；
           本条只关心**通道顺序**，位置摆回直观的 1/5/9/13。 */
        for (k = 0u; k < AMR_DMX_LAMPS; k++) {
            rwbg.start_ch[k] = (uint16_t)(1u + k * 4u);
        }

        scene_set(&s, 0, 255, 0, 0, AMR_DMX_MODE_ON, 0);      /* 红 */
        TEST_EQ(amr_dmx_build_frame(&rwbg, &s, 0u, f, sizeof(f), &len), AMR_OK);
        TEST_EQ(f[1], 255);     /* R ⇒ 槽 1 */
        TEST_EQ(f[2], 0);

        scene_set(&s, 0, 255, 255, 255, AMR_DMX_MODE_ON, 0);  /* 白 */
        TEST_EQ(amr_dmx_build_frame(&rwbg, &s, 0u, f, sizeof(f), &len), AMR_OK);
        TEST_EQ(f[2], 255);     /* W ⇒ 槽 2 */

        scene_set(&s, 0, 0, 255, 0, AMR_DMX_MODE_ON, 0);      /* 绿 */
        TEST_EQ(amr_dmx_build_frame(&rwbg, &s, 0u, f, sizeof(f), &len), AMR_OK);
        TEST_EQ(f[3], 255);     /* G ⇒ 槽 3 */

        scene_set(&s, 0, 0, 0, 255, AMR_DMX_MODE_ON, 0);      /* 蓝 */
        TEST_EQ(amr_dmx_build_frame(&rwbg, &s, 0u, f, sizeof(f), &len), AMR_OK);
        TEST_EQ(f[4], 255);     /* B ⇒ 槽 4 */
    }
    cfg.ch_order = AMR_DMX_CH_RGBW;      /* 复位 */

    /* ---------- 自检帧：绕开 ch_order，一次定出位置+槽位 ---------- */
    TEST_BEGIN("自检帧：4 条同时亮，每条只点一个槽位，且与 ch_order 无关");
    {
        /* 这条是本轮现场验证的**前提**，必须钉死：
           自检帧若被 ch_order 摆放污染，"看到什么颜色就是什么槽位"就不成立，
           现场观察会再次得出"内部自洽却互相矛盾"的结论。 */
        amr_dmx_cfg_t st;

        amr_dmx_default_cfg(&st);
        for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
            st.start_ch[i] = (uint16_t)(1u + i * 4u);   /* 位置摆直观：1/5/9/13 */
        }
        for (unsigned order = 0u; order < 2u; order++) {
            st.ch_order = (order == 0u) ? AMR_DMX_CH_RGBW : AMR_DMX_CH_WGBR;

            for (unsigned shift = 0u; shift < 4u; shift++) {
                unsigned lit = 0u;
                (void)amr_dmx_build_selftest_frame(&st, shift, f, sizeof(f), &len);
                TEST_EQ(len, 33);
                /* 每条灯带的 4 个槽位：有且仅有 1 个 = 255，其余 0 */
                for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
                    unsigned base = 1u + i * 4u;
                    for (unsigned j = 0u; j < 4u; j++) {
                        if (f[base + j] == 255u) {
                            lit++;
                            TEST_EQ(j, (i + shift) % 4u);
                        } else {
                            TEST_EQ(f[base + j], 0u);
                        }
                    }
                }
                TEST_EQ(lit, 4u);   /* 4 条灯带各点一个 */
            }
        }
    }

    TEST_BEGIN("定位帧：只亮指定那一条，其余全 0（位置判读的前提）");
    {
        /* 定位的前提是"只有一条亮" —— 全亮时无法分辨哪条是哪个位置，
           2026-10-10 前两轮观察的位置结论就是这样互相矛盾的。 */
        amr_dmx_cfg_t ps;

        amr_dmx_default_cfg(&ps);
        for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
            ps.start_ch[i] = (uint16_t)(1u + i * 4u);
        }
        for (unsigned s = 0u; s < AMR_DMX_LAMPS; s++) {
            (void)amr_dmx_build_pos_frame(&ps, s, f, sizeof(f), &len);
            TEST_EQ(len, 33);
            for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
                unsigned base = 1u + i * 4u;
                for (unsigned j = 0u; j < 4u; j++) {
                    unsigned want = (i == s) ? 255u : 0u;
                    TEST_EQ(f[base + j], want);
                }
            }
        }
        TEST_EQ(amr_dmx_build_pos_frame(&ps, AMR_DMX_LAMPS, f, sizeof(f), &len),
                AMR_ERR_PARAM);
    }

    /* ---------- 灯效：熄灭 / 常亮 ---------- */
    TEST_BEGIN("灯效 OFF ⇒ 四通道全 0（哪怕颜色是红的）");
    scene_set(&s, 0, 255, 0, 0, AMR_DMX_MODE_OFF, 0);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u, f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 0);
    TEST_EQ(f[4], 0);

    /* ---------- 灯效：闪烁（整数、可断言） ---------- */
    TEST_BEGIN("灯效 BLINK 2Hz：前半周期满亮、后半周期灭，周期 500ms");
    scene_set(&s, 0, 255, 0, 0, AMR_DMX_MODE_BLINK, 2);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u,        f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 255);                              /* t=0 → 亮 */
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 249000u,   f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 255);                              /* half=250000 前仍亮 */
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 300000u,   f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 0);                                /* 过半 → 灭 */
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 500000u,   f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 255);                              /* 新周期 → 又亮 */

    /* ---------- 灯效：呼吸（三角波） ---------- */
    TEST_BEGIN("灯效 BREATH 2Hz：0→255→0 三角波，中点约 127");
    scene_set(&s, 0, 255, 255, 255, AMR_DMX_MODE_BREATH, 2);
    /* 用 W 通道观察（分离法下白=纯W，最干净） */
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u,       f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[4], 0);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 125000u,  f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[4], 127);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 250000u,  f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[4], 255);                             /* 峰值 */
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 375000u,  f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[4], 127);

    /* ---------- 灯效边界 ---------- */
    TEST_BEGIN("灯效防呆：freq=0 不除零（退化为 1Hz 照常工作）");
    scene_set(&s, 0, 255, 0, 0, AMR_DMX_MODE_BLINK, 0);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u, f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 255);

    TEST_BEGIN("灯效防呆：非法模式 ⇒ 熄灭（失效安全，而不是乱闪）");
    scene_set(&s, 0, 255, 0, 0, (amr_dmx_mode_t)99, 0);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u, f, sizeof(f), &len), AMR_OK);
    TEST_EQ(f[1], 0);

    /* ---------- 参数校验 ---------- */
    TEST_BEGIN("参数：容量不足 / 映射越界 必须报错，不能静默跳过");
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u, f, AMR_DMX_FRAME_LEN - 1u, &len),
            AMR_ERR_PARAM);
    {
        amr_dmx_cfg_t bad = cfg;
        bad.start_ch[0] = 510u;                    /* 510+3 = 513 > 512 */
        TEST_EQ(amr_dmx_build_frame(&bad, &s, 0u, f, sizeof(f), &len), AMR_ERR_PARAM);
        bad.start_ch[0] = 0u;                      /* 0 = 未配置 ⇒ 跳过 */
        TEST_EQ(amr_dmx_build_frame(&bad, &s, 0u, f, sizeof(f), &len), AMR_OK);
        /* 只剩灯1~3（通道 5~16）⇒ 最大用 16，余量 16 ⇒ 帧长仍是 33 */
        TEST_EQ(len, 33);
    }
    TEST_EQ(amr_dmx_build_frame(NULL, &s, 0u, f, sizeof(f), &len), AMR_ERR_PARAM);
    TEST_EQ(amr_dmx_build_frame(&cfg, &s, 0u, f, sizeof(f), NULL), AMR_ERR_PARAM);

    /* ---------- 优先级 ---------- */
    TEST_BEGIN("优先级：分层抢占 NORMAL < CHARGING < SAFETY");
    amr_dmx_reset();
    (void)memset(&s, 0, sizeof(s));
    scene_set(&s, 0, 255, 0, 0, AMR_DMX_MODE_ON, 0);   /* 红 */
    TEST_EQ(amr_dmx_submit(AMR_DMX_PRIO_NORMAL, &s), AMR_OK);
    TEST_EQ(amr_dmx_active_scene(&got), AMR_OK);
    TEST_EQ(got.lamp[0].r, 255);
    TEST_EQ(got.lamp[0].g, 0);                          /* 只有 NORMAL ⇒ 红 */

    {
        amr_dmx_scene_t y;
        (void)memset(&y, 0, sizeof(y));
        scene_set(&y, 0, 255, 255, 0, AMR_DMX_MODE_ON, 0);  /* 黄 */
        TEST_EQ(amr_dmx_submit(AMR_DMX_PRIO_CHARGING, &y), AMR_OK);
    }
    TEST_EQ(amr_dmx_active_scene(&got), AMR_OK);
    TEST_EQ(got.lamp[0].r, 255);
    TEST_EQ(got.lamp[0].g, 255);                        /* CHARGING 抢占 ⇒ 黄 */
    TEST_EQ(got.lamp[0].b, 0);

    {
        amr_dmx_scene_t b;
        (void)memset(&b, 0, sizeof(b));
        scene_set(&b, 0, 0, 0, 255, AMR_DMX_MODE_ON, 0);  /* 蓝 */
        TEST_EQ(amr_dmx_submit(AMR_DMX_PRIO_SAFETY, &b), AMR_OK);
    }
    TEST_EQ(amr_dmx_active_scene(&got), AMR_OK);
    TEST_EQ(got.lamp[0].b, 255);                        /* SAFETY 抢占 ⇒ 蓝 */
    TEST_EQ(got.lamp[0].g, 0);

    TEST_BEGIN("优先级：清掉高层后回退到下一层（故障恢复 ⇒ 回到充电显示）");
    TEST_EQ(amr_dmx_clear(AMR_DMX_PRIO_SAFETY), AMR_OK);
    TEST_EQ(amr_dmx_active_scene(&got), AMR_OK);
    TEST_EQ(got.lamp[0].r, 255);
    TEST_EQ(got.lamp[0].g, 255);                        /* 回到黄色 */
    TEST_EQ(got.lamp[0].b, 0);
    TEST_EQ(amr_dmx_clear(AMR_DMX_PRIO_CHARGING), AMR_OK);
    TEST_EQ(amr_dmx_active_scene(&got), AMR_OK);
    TEST_EQ(got.lamp[0].g, 0);                          /* 回到红色 */

    TEST_BEGIN("无有效层 ⇒ 返回全灭场景（宁可全灭，不显示不确定颜色）");
    amr_dmx_reset();
    TEST_EQ(amr_dmx_active_scene(&got), AMR_OK);
    for (unsigned i = 0u; i < AMR_DMX_LAMPS; i++) {
        TEST_EQ(got.lamp[i].mode, AMR_DMX_MODE_OFF);
    }
    TEST_EQ(amr_dmx_submit((amr_dmx_priority_t)9, &s), AMR_ERR_PARAM);
}
