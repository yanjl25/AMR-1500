/**
 * @file    cmd_arbiter.c
 * @brief   L3 命令仲裁（变化率平滑）实现 —— 契约与设计理由见 interfaces/cmd_arbiter.h。
 */
#include "cmd_arbiter.h"

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

/**
 * 内部当前值用**千分之一单位**保存，不用整数 mm/s。
 *
 * 理由是一条很朴素的算术：5 ms 周期、500 mm/s² ⇒ 每拍只有 **2.5 mm/s** 的余量。
 * 若当前值存整数 mm/s，`500 × 5000 / 1000000 = 2`（整除截断）⇒ 实际变化率变成
 * 400 mm/s²，比设定低 **20%**，而且**每拍都截断、不会自消**。
 * 台架上这只会表现为"加速比设定的慢一点"，没有人会去怀疑一个 20% 的静默偏差。
 * ⇒ 存千分之一单位后 `500 × 5000 / 1000 = 2500`（= 2.5 mm/s），**精确**。
 */
static int64_t       s_v_milli;
static int64_t       s_w_milli;
static amr_time_us_t s_t;

/* ------------------------------------------------------------------ */
/* 内部                                                                */
/* ------------------------------------------------------------------ */

static int64_t abs64(int64_t x)
{
    return (x < 0) ? -x : x;
}

/**
 * 朝 `target_milli` 推进一步，返回新的当前值（千分之一单位）。
 *
 * 加速与减速用不同斜率：比较的是**绝对值** ⇒ "从 +800 反向到 −800"这种
 * 穿越 0 的过程按减速处理（它先变小、再反向变大），符合直觉。
 */
static int64_t ramp_one(int64_t target_milli, int64_t cur_milli,
                        amr_time_us_t dt, int32_t acc, int32_t dec)
{
    const int32_t rate = (abs64(target_milli) >= abs64(cur_milli)) ? acc : dec;
    const int64_t want = target_milli - cur_milli;

    /* rate(mm/s²) × dt(µs) / 1e6 = mm/s；再 ×1000 换成千分之一单位 ⇒ /1000。 */
    int64_t step = ((int64_t)rate * (int64_t)dt) / 1000;

    if (step < 1) {
        step = 1;       /* dt 极小时也必须能动，否则目标永远追不上 */
    }
    if (want > step) {
        return cur_milli + step;
    }
    if (want < -step) {
        return cur_milli - step;
    }
    return target_milli;
}

/* ------------------------------------------------------------------ */
/* 对外                                                                */
/* ------------------------------------------------------------------ */

void amr_arbiter_init(void)
{
    amr_arbiter_reset();
    s_t = 0u;
}

void amr_arbiter_reset(void)
{
    /* ⚠️ **刻意不动 `s_t`**：若在这里把时间基清零，下一拍算出的 dt 会变成
       "上电至今"（被夹到 50 ms 上限）—— 那还算安全；但真正的问题是
       `reset()` 会在停车期间**每拍被调用**，时间基被反复清零后，
       `dt` 将不再反映真实间隔，平滑量随之变得不可预期。
       ⇒ 归零只归速度，时间基由 `apply()` 自己维护。 */
    s_v_milli = 0;
    s_w_milli = 0;
}

void amr_arbiter_apply(amr_time_us_t now, amr_mm_t *linear, amr_mrad_t *angular)
{
    amr_time_us_t dt;

    if ((linear == NULL) || (angular == NULL)) {
        return;
    }

    dt = amr_time_diff(now, s_t);
    if (dt > (amr_time_us_t)AMR_ARBITER_DT_MAX_US) {
        dt = (amr_time_us_t)AMR_ARBITER_DT_MAX_US;
    }
    s_t = now;

    s_v_milli = ramp_one((int64_t)(*linear) * 1000, s_v_milli, dt,
                         AMR_ARBITER_ACCEL_MM_S2, AMR_ARBITER_DECEL_MM_S2);
    s_w_milli = ramp_one((int64_t)(*angular) * 1000, s_w_milli, dt,
                         AMR_ARBITER_ALPHA_MRAD_S2, AMR_ARBITER_ALPHA_DEC_MRAD_S2);

    *linear  = (amr_mm_t)(s_v_milli / 1000);
    *angular = (amr_mrad_t)(s_w_milli / 1000);
}
