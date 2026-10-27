/**
 * @file    safety_channel.c
 * @brief   通道处理实现（纯 C，可在 PC 上单测）。
 *
 * 本文件**不得**包含 FreeRTOS / HAL / LwIP 头（见 firmware/CMakeLists.txt
 * 对 amr_core 的约束）。设计与现场分配见 interfaces/safety_channel.h。
 */
#include "safety_channel.h"

#include "di_filter.h"

#include <stddef.h>

/* ------------------------------------------------------------------ */
/* 映射表 —— 每个 DI 通道一行                                          */
/*                                                                     */
/* ⚠️ 极性的依据是**现场器件是常开还是常闭**，不是"习惯上低有效"。      */
/*    两组恰好相反，这是本文件最容易搞错的地方：                        */
/*                                                                     */
/* 【常开类 → active_high = false（低电平 = 有信号）】                  */
/*   限位（`IN00`/`IN01`）、防撞条（`IN10`/`IN11`）：                    */
/*     开关**常开**，一端接 GND、另一端接 INxx；                        */
/*     动作导通 → INxx 被拉到 GND → 光耦由 ICOM(+24V) 导通 → 引脚拉低  */
/*     ⇒ 低电平 = 有信号 = 触发。                                       */
/*                                                                     */
/* 【常闭类 → active_high = true（高电平 = 有信号）】                   */
/*   急停（`IN13`）：`M24(0V)` → 4 个急停按钮**常闭串联** → INxx。       */
/*     回路**闭合**（正常）时 INxx 被拉到 0V ⇒ 光耦导通 ⇒ **低电平**，  */
/*     而那恰恰是"正常"，不是"触发"；                                  */
/*     按下急停 ⇒ 回路**断开** ⇒ INxx 悬空 ⇒ **高电平**。               */
/*     ⇒ 必须配成高有效，否则"回路完好"会被读成"急停触发"。            */
/*                                                                     */
/*    2026-09-30 实车暴露：此处原为 false（沿用防撞条的极性），           */
/*    导致 `ESTOP` 恒置位、`mv=0`、整车不允许运动。已改正。             */
/*    ⚠️ 教训：**常闭回路的极性必须单独确认**，不能整表照抄。            */
/*                                                                     */
/* 顺带：急停配成高有效后，**断线（悬空=高）= 急停 = fail-safe**，       */
/*       与下面"断线无信号"那条相反 —— 常闭类天然更安全。               */
/*                                                                     */
/* ⚠️ 对**常开类**（限位/防撞条）："断线 = 无信号 = 允许运动"是**已知并  */
/*    已接受**的风险（用户决定暂时不考虑）。                            */
/*    此处如实记录，避免将来被当成实现缺陷去查。                        */
/* ------------------------------------------------------------------ */

static const amr_di_map_t k_map[AMR_DI_COUNT] = {
    /* ch,              src,                        active_high, need,               window,               edge */
    { AMR_DI_IN00, AMR_SSRC_LIMIT_LIFT_UP,   false, AMR_DI_NEED_SAMPLES, AMR_DI_WINDOW_SAMPLES, AMR_DI_EDGE_LIMIT },
    { AMR_DI_IN01, AMR_SSRC_LIMIT_LIFT_DOWN, false, AMR_DI_NEED_SAMPLES, AMR_DI_WINDOW_SAMPLES, AMR_DI_EDGE_LIMIT },

    /* 旋转原点：homing 的参考点，**不是安全互锁** —— 撞到它不需要停车。 */
    { AMR_DI_IN02, AMR_SSRC_COUNT,           false, AMR_DI_NEED_SAMPLES, AMR_DI_WINDOW_SAMPLES, AMR_DI_EDGE_LIMIT },

    /* IN03 local reset button: normalized low-active input, never a direction
       interlock. Startup supervisor separately enables/validates its use. */
    { AMR_DI_IN03, AMR_SSRC_COUNT,           false, AMR_DI_NEED_SAMPLES, AMR_DI_WINDOW_SAMPLES, AMR_DI_EDGE_LIMIT },

    { AMR_DI_IN10, AMR_SSRC_BUMPER_FRONT,    false, AMR_DI_NEED_SAMPLES, AMR_DI_WINDOW_SAMPLES, AMR_DI_EDGE_LIMIT },
    { AMR_DI_IN11, AMR_SSRC_BUMPER_REAR,     false, AMR_DI_NEED_SAMPLES, AMR_DI_WINDOW_SAMPLES, AMR_DI_EDGE_LIMIT },

    /* 开关机（原厂 J2.27，原表的 DI_CHG_IN 已决定不做，此脚改作开关机）。
       ⚠️ active_high = **true**：与急停同为**常闭**回路（`M24` → 按钮 → INxx），
          闭合是"未按"，断开（高）才是"按下"。
       不进表决（`src = AMR_SSRC_COUNT`）—— 它不是安全互锁，只是状态。
       配成高有效是为了与 `docs/pin-map.md` 的语义一致：
       **"有信号" = 按下开关机**。 */
    { AMR_DI_IN12, AMR_SSRC_COUNT,           true,  AMR_DI_NEED_SAMPLES, AMR_DI_WINDOW_SAMPLES, AMR_DI_EDGE_LIMIT },

    /* 急停状态反馈：动力由驱动器硬切，MCU 侧据此做软件保护与上报。
       ⚠️ active_high = **true**：急停是**常闭串联**回路，
          闭合（低电平）是"正常"，断开（高电平）才是"急停"。
          配反会让回路完好被读成急停，整车动弹不得（2026-09-30 实车踩过）。 */
    { AMR_DI_IN13, AMR_SSRC_ESTOP,           true,  AMR_DI_NEED_SAMPLES, AMR_DI_WINDOW_SAMPLES, AMR_DI_EDGE_LIMIT },
};

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

static amr_di_filter_t s_flt[AMR_DI_COUNT];
static bool            s_logic[AMR_DI_COUNT];    /**< 归一化后的"有信号"  */
static bool            s_active[AMR_SSRC_COUNT]; /**< 交给表决的输入      */

/* ------------------------------------------------------------------ */
/* 查询                                                                */
/* ------------------------------------------------------------------ */

const amr_di_map_t *amr_safety_channel_map(size_t *count)
{
    if (count != NULL) {
        *count = (size_t)AMR_DI_COUNT;
    }
    return k_map;
}

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */

void amr_safety_channel_init(void)
{
    unsigned i;

    for (i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
        /* 两个初值都取"无信号"，理由不同：
             initial    —— 板上 DI 空闲时被 4.7K 上拉到高电平，实际就是无信号。
                           若按"上电即有信号"初始化，防撞条会在上电瞬间被记成
                           故障并**锁存**，机器必须人工清除才能动。
             fail_safe  —— 只在输入失稳（振荡）时才取。取"有信号"是安全方向：
                           防撞条进水乱抖、光耦半损坏时，宁可挡住不让动。 */
        amr_di_filter_init(&s_flt[i],
                           /* initial   = */ false,
                           k_map[i].need,
                           /* fail_safe = */ true,
                           k_map[i].window_len,
                           k_map[i].edge_limit);
        s_logic[i] = false;
    }

    for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
        s_active[i] = false;
    }
}

/* ------------------------------------------------------------------ */
/* 单步                                                                */
/* ------------------------------------------------------------------ */

amr_rc_t amr_safety_channel_step(uint8_t raw_bits)
{
    unsigned i;

    /* ---- 1. 归一化 + 消抖 ----
       顺序很重要：**先归一化成"有信号"，再消抖**。
       这样消抖器工作在逻辑域，它的 fail_safe 就是统一的"有信号"，
       不需要按每路的极性去换算 —— 极性只在这里出现一次。 */
    for (i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
        const bool bit = (((raw_bits >> i) & 1u) != 0u);

        /* (引脚电平 == 高有效?) 即"有信号"：
             低有效 + 引脚为低 -> true
             高有效 + 引脚为高 -> true
           其余为 false。 */
        const bool logic = (bit == k_map[i].active_high);

        s_logic[i] = amr_di_filter_step(&s_flt[i], logic);
    }

    /* ---- 2. 映射到表决输入 ----
       先整体清零再赋值：某路的映射被删掉时，对应的表决输入必须回到
       false，而不是保留上一周期的旧值。 */
    for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
        s_active[i] = false;
    }
    for (i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
        if ((unsigned)k_map[i].src < (unsigned)AMR_SSRC_COUNT) {
            s_active[k_map[i].src] = s_logic[i];
        }
    }

    return AMR_OK;
}

bool amr_safety_channel_di(amr_di_ch_t ch)
{
    if ((unsigned)ch >= (unsigned)AMR_DI_COUNT) {
        return false;
    }
    return s_logic[ch];
}

const bool *amr_safety_channel_active(void)
{
    return s_active;
}

bool amr_safety_channel_unstable(amr_di_ch_t ch)
{
    if ((unsigned)ch >= (unsigned)AMR_DI_COUNT) {
        return false;
    }
    return s_flt[ch].forced;
}
