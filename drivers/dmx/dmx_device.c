/**
 * @file    dmx_device.c
 * @brief   L2 灯带设备层实现 —— 场景分层、灯效调制、RGB→RGBW、组帧。
 *
 * 全部为纯逻辑，不含任何 HAL 调用，可直接在 PC 上单测。
 */
#include "dmx_device.h"

#include "critical.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* 常量                                                                */
/* ------------------------------------------------------------------ */

/** 呼吸/闪烁频率上限（Hz）。手册建议 ≤10，这里放宽到 50 兼作防呆。 */
#define AMR_DMX_FREQ_MAX     50u

/** 频率换算用的一秒（微秒）。 */
#define AMR_DMX_ONE_SEC_US   1000000u

/** 帧尾余量通道数下限：即使一个灯位都没配，也发这么多通道。 */
#define AMR_DMX_CH_MIN       16u

/** `tail_channels` 的默认值。 */
#define AMR_DMX_TAIL_DEFAULT 16u

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

typedef struct {
    amr_dmx_scene_t scene;
    bool            valid;
    bool            leased;
    amr_time_us_t   stamp, ttl;
} dmx_layer_t;

/** 分层保存：数值大的优先级"抢占"数值小的。 */
static dmx_layer_t s_layer[(unsigned)AMR_DMX_PRIO_SAFETY + 1u];
static amr_dmx_scene_t s_local_scene;
static bool s_local_valid,s_local_override;

/* ------------------------------------------------------------------ */
/* 内部                                                                */
/* ------------------------------------------------------------------ */

/** 频率 → 周期（µs），并把 0Hz 收敛到 1Hz（**杜绝除零**）。 */
static uint32_t dmx_period_us(uint8_t freq_hz)
{
    uint32_t f = (freq_hz == 0u) ? 1u : (uint32_t)freq_hz;

    if (f > AMR_DMX_FREQ_MAX) {
        f = AMR_DMX_FREQ_MAX;
    }
    return AMR_DMX_ONE_SEC_US / f;
}

/**
 * 灯效 → 亮度系数（0~255）。
 *
 * 呼吸用**三角波**而不是正弦：整数算得出来、可单测、且视觉上与正弦无明显差别。
 * 时间基准取 `now` 的低 32 位即可（回绕对三角波无影响）。
 */
static uint8_t dmx_level(const amr_dmx_lamp_t *lp, amr_time_us_t now)
{
    uint32_t period;
    uint32_t half;
    uint32_t ph;

    switch (lp->mode) {
    case AMR_DMX_MODE_ON:
        return 255u;

    case AMR_DMX_MODE_OFF:
        return 0u;

    case AMR_DMX_MODE_BREATH:
        period = dmx_period_us(lp->freq_hz);
        half   = period / 2u;
        ph     = (uint32_t)now % period;
        if (half == 0u) {
            return 255u;               /* 周期被压到 0（freq 极大）时退化为常亮 */
        }
        if (ph < half) {               /* 上升沿 */
            return (uint8_t)(ph * 255u / half);
        }
        return (uint8_t)((period - ph) * 255u / half);   /* 下降沿 */

    case AMR_DMX_MODE_BLINK:
        period = dmx_period_us(lp->freq_hz);
        half   = period / 2u;
        ph     = (uint32_t)now % period;
        return (ph < half) ? 255u : 0u;

    default:
        /* 非法模式 ⇒ 熄灭。灯效出错时"不亮"比"乱闪"安全。 */
        return 0u;
    }
}

/**
 * RGB888 → 灯带的 4 个 DMX 通道。
 *
 * 分两步：先算出 R,G,B,W 四个**语义量**，再按 `ch_order` 摆进通道 ——
 * 顺序是灯带硬件的事（实测得来），与算法无关，分开写才不会被顺序问题
 * 混进颜色算法里。
 */
static void dmx_rgb_to_rgbw(uint8_t r, uint8_t g, uint8_t b,
                             amr_dmx_w_t st, amr_dmx_ch_order_t ord,
                             uint8_t out[4])
{
    uint8_t v[4];   /* v[0..3] 固定是 R,G,B,W 的语义值 */

    if (st == AMR_DMX_W_SPLIT) {
        uint8_t m = (r < g) ? r : g;
        if (b < m) {
            m = b;
        }
        v[0] = (uint8_t)(r - m);
        v[1] = (uint8_t)(g - m);
        v[2] = (uint8_t)(b - m);
        v[3] = m;
    } else {
        v[0] = r;
        v[1] = g;
        v[2] = b;
        v[3] = 0u;
    }

    if (ord == AMR_DMX_CH_RWBG) {
        /* ★ 2026-10-10 最终实测：第1槽=R、第2槽=W、第3槽=G、第4槽=B
           （三轮观察交叉验证，见 dmx_device.h 里 amr_dmx_ch_order_t 的说明） */
        out[0] = v[0];   /* R */
        out[1] = v[3];   /* W */
        out[2] = v[1];   /* G */
        out[3] = v[2];   /* B */
    } else if (ord == AMR_DMX_CH_GRBW) {
        /* 2026-10-10 误判值（用错了位置映射去解读自检帧），保留仅可回溯 */
        out[0] = v[1];   /* G */
        out[1] = v[0];   /* R */
        out[2] = v[2];   /* B */
        out[3] = v[3];   /* W */
    } else if (ord == AMR_DMX_CH_WGBR) {
        /* 历史误判值，保留仅可回溯 */
        out[0] = v[3];   /* W */
        out[1] = v[1];   /* G */
        out[2] = v[2];   /* B */
        out[3] = v[0];   /* R */
    } else {
        out[0] = v[0];   /* R */
        out[1] = v[1];   /* G */
        out[2] = v[2];   /* B */
        out[3] = v[3];   /* W */
    }
}

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */

void amr_dmx_default_cfg(amr_dmx_cfg_t *cfg)
{
    if (cfg == NULL) {
        return;
    }
    /* ⚠️ 2026-10-10 **上板实测**（"定位帧"：每档只亮一条，不解读颜色）：
     *     通道  1~4  → 右前      通道  9~12 → 左后
     *     通道  5~8  → 左前      通道 13~16 → 右后
     *   ⇒ 4 条灯带出厂地址连续且互不重叠（**不需要写码器**），
     *     但**安装位置与地址顺序不一致**，必须按下表填而不能按通道序填。
     *
     *   ✅ 交叉印证：与此前"流水灯"那轮的独立观察**完全一致**（那一轮也是
     *      ch1-4→右前、ch5-8→左前、ch9-12→左后、ch13-16→右后）。
     *      两轮方法不同、结论相同 ⇒ 这条映射可信。
     *
     *   ⚠️ 这是**这台车**的接线结果。换车/换灯带必须重跑定位，且
     *     必须在板子稳定运行时做（见 dmx_device.h 里 start_ch[] 的说明）。 */
    cfg->start_ch[AMR_DMX_LAMP_LF] = 5u;    /* 左前 */
    cfg->start_ch[AMR_DMX_LAMP_RF] = 1u;    /* 右前 */
    cfg->start_ch[AMR_DMX_LAMP_LR] = 9u;    /* 左后 */
    cfg->start_ch[AMR_DMX_LAMP_RR] = 13u;   /* 右后 */

    cfg->w_strategy   = AMR_DMX_W_SPLIT;
    cfg->tail_channels = AMR_DMX_TAIL_DEFAULT;
    cfg->ch_order     = AMR_DMX_CH_RWBG;   /* 2026-10-10 三轮交叉验证（见 amr_dmx_ch_order_t） */
}

void amr_dmx_scene_clear(amr_dmx_scene_t *scene)
{
    unsigned i;

    if (scene == NULL) {
        return;
    }
    for (i = 0u; i < AMR_DMX_LAMPS; i++) {
        scene->lamp[i].r       = 0u;
        scene->lamp[i].g       = 0u;
        scene->lamp[i].b       = 0u;
        scene->lamp[i].mode    = AMR_DMX_MODE_OFF;
        scene->lamp[i].freq_hz = 0u;
    }
}

void amr_dmx_scene_set_lamp(amr_dmx_scene_t *scene, unsigned lamp,
                            uint8_t r, uint8_t g, uint8_t b,
                            amr_dmx_mode_t mode, uint8_t freq_hz)
{
    if ((scene == NULL) || (lamp >= AMR_DMX_LAMPS)) {
        return;
    }
    scene->lamp[lamp].r       = r;
    scene->lamp[lamp].g       = g;
    scene->lamp[lamp].b       = b;
    scene->lamp[lamp].mode    = mode;
    scene->lamp[lamp].freq_hz = freq_hz;
}

void amr_dmx_scene_set_all(amr_dmx_scene_t *scene,
                           uint8_t r, uint8_t g, uint8_t b,
                           amr_dmx_mode_t mode, uint8_t freq_hz)
{
    unsigned i;

    if (scene == NULL) {
        return;
    }
    for (i = 0u; i < AMR_DMX_LAMPS; i++) {
        scene->lamp[i].r       = r;
        scene->lamp[i].g       = g;
        scene->lamp[i].b       = b;
        scene->lamp[i].mode    = mode;
        scene->lamp[i].freq_hz = freq_hz;
    }
}

amr_rc_t amr_dmx_submit(amr_dmx_priority_t prio, const amr_dmx_scene_t *scene)
{
    if ((scene == NULL) || ((unsigned)prio > (unsigned)AMR_DMX_PRIO_SAFETY)) {
        return AMR_ERR_PARAM;
    }
    /* s_layer 有多个写者（microros light_callback、safety_tick）与一个读者
       （DmxTask），scene 是整块拷贝，必须进临界区防撕裂。 */
    amr_critical_enter();
    s_layer[(unsigned)prio].scene  = *scene;
    s_layer[(unsigned)prio].valid  = true;
    s_layer[(unsigned)prio].leased = false;
    amr_critical_exit();
    return AMR_OK;
}

amr_rc_t amr_dmx_submit_local(const amr_dmx_scene_t *scene,bool override_remote)
{
    if(scene==NULL){return AMR_ERR_PARAM;}
    amr_critical_enter();s_local_scene=*scene;s_local_valid=true;
    s_local_override=override_remote;amr_critical_exit();return AMR_OK;
}

amr_rc_t amr_dmx_submit_for(amr_dmx_priority_t prio, const amr_dmx_scene_t *scene,
                           amr_time_us_t now, amr_time_us_t ttl)
{
    dmx_layer_t *layer;
    if (scene == NULL || (unsigned)prio >= (unsigned)AMR_DMX_PRIO_SAFETY ||
        ttl == 0u || ttl > 10000000u) { return AMR_ERR_PARAM; }
    amr_critical_enter();
    layer = &s_layer[(unsigned)prio];
    layer->scene = *scene; layer->stamp = now; layer->ttl = ttl;
    layer->leased = true; layer->valid = true;
    amr_critical_exit();
    return AMR_OK;
}

void amr_dmx_expire(amr_time_us_t now)
{
    unsigned p;
    amr_critical_enter();
    for (p = 0u; p < (unsigned)AMR_DMX_PRIO_SAFETY; p++) {
        dmx_layer_t *layer = &s_layer[p];
        if (layer->valid && layer->leased && amr_time_reached(now, layer->stamp) &&
            amr_time_diff(now, layer->stamp) >= layer->ttl) {
            layer->valid = false; /* 失效锁定，计时完整回绕也不会重新生效 */
        }
    }
    amr_critical_exit();
}

void amr_dmx_clear_remote(void)
{
    amr_critical_enter();
    memset(s_layer, 0, sizeof(s_layer[0]) * (unsigned)AMR_DMX_PRIO_SAFETY);
    amr_critical_exit();
}

amr_rc_t amr_dmx_clear(amr_dmx_priority_t prio)
{
    if ((unsigned)prio > (unsigned)AMR_DMX_PRIO_SAFETY) {
        return AMR_ERR_PARAM;
    }
    amr_critical_enter();
    s_layer[(unsigned)prio].valid = false;
    (void)memset(&s_layer[(unsigned)prio].scene, 0, sizeof(s_layer[0].scene));
    amr_critical_exit();
    return AMR_OK;
}

void amr_dmx_reset(void)
{
    amr_critical_enter();
    (void)memset(s_layer, 0, sizeof(s_layer));
    s_local_valid=s_local_override=false;
    memset(&s_local_scene,0,sizeof(s_local_scene));
    amr_critical_exit();
}

amr_rc_t amr_dmx_active_scene(amr_dmx_scene_t *out)
{
    unsigned p;
    bool     found = false;

    if (out == NULL) {
        return AMR_ERR_PARAM;
    }

    /* 在临界区内完成"找最高有效层 + 一次整块拷贝"，保证 out 拿到的是
       原子快照，不会读到写者写了一半的场景。 */
    amr_critical_enter();
    for (p = (unsigned)AMR_DMX_PRIO_SAFETY; p <= (unsigned)AMR_DMX_PRIO_SAFETY; p--) {
        if(p<(unsigned)AMR_DMX_PRIO_SAFETY && s_local_valid && s_local_override){
            *out=s_local_scene;found=true;break;
        }
        if (s_layer[p].valid) {
            *out = s_layer[p].scene;
            found = true;
            break;
        }
        if (p == 0u) {
            break;
        }
    }
    if(!found && s_local_valid){*out=s_local_scene;found=true;}
    amr_critical_exit();

    if (!found) {
        /* 没有任何有效层 ⇒ 全灭（失效安全：宁可全灭，不要显示不确定的颜色） */
        (void)memset(out, 0, sizeof(*out));
        for (p = 0u; p < AMR_DMX_LAMPS; p++) {
            out->lamp[p].mode = AMR_DMX_MODE_OFF;
        }
    }
    return AMR_OK;
}

amr_rc_t amr_dmx_build_frame(const amr_dmx_cfg_t *cfg,
                             const amr_dmx_scene_t *scene, amr_time_us_t now,
                             uint8_t *out, unsigned cap, unsigned *out_len)
{
    unsigned i;
    unsigned j;
    unsigned max_ch = 0u;      /* 最大使用通道号（1 基）*/
    unsigned n_ch;

    if ((cfg == NULL) || (scene == NULL) || (out == NULL) || (out_len == NULL)) {
        return AMR_ERR_PARAM;
    }
    if (cap < AMR_DMX_FRAME_LEN) {
        return AMR_ERR_PARAM;
    }

    /* ---- 先扫一遍：算需要多少通道，并在这里把"映射越界"挡掉 ----
       （集中在一处报错，而不是散在两个循环里 —— 散着容易漏掉某条路径） */
    for (i = 0u; i < AMR_DMX_LAMPS; i++) {
        unsigned end_ch;

        if (cfg->start_ch[i] < 1u) {
            continue;                    /* 该灯位未配置映射 */
        }
        end_ch = (unsigned)cfg->start_ch[i] + 3u;   /* 占 4 通道 */
        if (end_ch > AMR_DMX_CHANNELS) {
            return AMR_ERR_PARAM;
        }
        if (end_ch > max_ch) {
            max_ch = end_ch;
        }
    }

    n_ch = max_ch + (unsigned)cfg->tail_channels;
    if (n_ch < AMR_DMX_CH_MIN) {
        n_ch = AMR_DMX_CH_MIN;
    }
    if (n_ch > AMR_DMX_CHANNELS) {
        n_ch = AMR_DMX_CHANNELS;
    }

    /* 未使用的通道必须为 0，否则灯带会沿用上一帧的残留值 */
    (void)memset(out, 0, n_ch + 1u);
    out[0] = AMR_DMX_START_CODE;

    for (i = 0u; i < AMR_DMX_LAMPS; i++) {
        const amr_dmx_lamp_t *lp = &scene->lamp[i];
        const uint8_t          lvl = dmx_level(lp, now);
        uint8_t                v[4];
        unsigned               base;

        if (cfg->start_ch[i] < 1u) {
            continue;
        }
        /* n_ch >= 所有配置灯位的 end_ch（上面已算出 max_ch），故此处不会越界 */
        base = (unsigned)cfg->start_ch[i] - 1u;   /* 转 0 基 */

        dmx_rgb_to_rgbw((uint8_t)((uint16_t)lp->r * lvl / 255u),
                        (uint8_t)((uint16_t)lp->g * lvl / 255u),
                        (uint8_t)((uint16_t)lp->b * lvl / 255u),
                        cfg->w_strategy, cfg->ch_order, v);

        for (j = 0u; j < 4u; j++) {
            out[1u + base + j] = v[j];
        }
    }

    *out_len = n_ch + 1u;
    return AMR_OK;
}

/**
 * @brief 生成"单通道自检"帧 —— **直接写 DMX 槽位，绕开 `ch_order`**。
 *
 * 用途：一次性、且**无歧义地**同时定出两件事：
 *   ① 每条灯带占哪些通道（哪个物理位置亮）
 *   ② 灯带内部 4 槽位分别是什么颜色（`ch_order` 的真值）
 *
 * 为什么必须绕开 `ch_order`：如果用 `build_frame` 生成自检帧，颜色就会先被
 * 我**假设**的顺序摆放，再去和实际显示比对 —— 假设错了，比对结果就没有意义
 * （这正是 2026-10-10 前后两轮观察互相矛盾却各自"内部自洽"的原因）。
 * 这里只写"第 k 槽 = 255，其余为 0"，看到的颜色**就是**该槽位的真实身份。
 *
 * 帧内容：第 i 条灯带（`start_ch[i]`）的槽位 `(i + shift) % 4` 置 255。
 * `shift` 用来让同一条灯带在不同轮次点亮不同槽位，两轮即可互相印证。
 */
amr_rc_t amr_dmx_build_selftest_frame(const amr_dmx_cfg_t *cfg, unsigned shift,
                                       uint8_t *out, unsigned cap, unsigned *out_len)
{
    unsigned i;
    unsigned max_ch = 0u;
    unsigned n_ch;

    if ((cfg == NULL) || (out == NULL) || (out_len == NULL)) {
        return AMR_ERR_PARAM;
    }
    if (cap < AMR_DMX_FRAME_LEN) {
        return AMR_ERR_PARAM;
    }

    for (i = 0u; i < AMR_DMX_LAMPS; i++) {
        unsigned end_ch;

        if (cfg->start_ch[i] < 1u) {
            continue;
        }
        end_ch = (unsigned)cfg->start_ch[i] + 3u;
        if (end_ch > AMR_DMX_CHANNELS) {
            return AMR_ERR_PARAM;
        }
        if (end_ch > max_ch) {
            max_ch = end_ch;
        }
    }

    n_ch = max_ch + (unsigned)cfg->tail_channels;
    if (n_ch < AMR_DMX_CH_MIN) {
        n_ch = AMR_DMX_CH_MIN;
    }
    if (n_ch > AMR_DMX_CHANNELS) {
        n_ch = AMR_DMX_CHANNELS;
    }

    (void)memset(out, 0, n_ch + 1u);
    out[0] = AMR_DMX_START_CODE;

    for (i = 0u; i < AMR_DMX_LAMPS; i++) {
        unsigned base;
        unsigned slot;

        if (cfg->start_ch[i] < 1u) {
            continue;
        }
        base = (unsigned)cfg->start_ch[i] - 1u;
        slot = (i + shift) % 4u;
        out[1u + base + slot] = 255u;
    }

    *out_len = n_ch + 1u;
    return AMR_OK;
}

/**
 * @brief 生成"定位帧" —— **只点亮 `strip` 这一条灯带**（它那 4 个通道全亮）。
 *
 * 与自检帧的分工：
 *   `amr_dmx_build_selftest_frame` → 4 条全亮、每条点**一个不同槽位** ⇒ 定**槽位顺序**
 *   本函数                       → **只亮一条**、4 槽全亮       ⇒ 定**通道↔位置**
 *
 * ⚠️ 为什么定位必须"只亮一条"：全亮时无法分辨哪条是哪个位置，
 *    而 2026-10-10 前两轮观察的"位置"结论就是这样互相矛盾的。
 *    定位帧**不需要解读颜色**，只看"哪条亮"即可 —— 所以刻意不做任何
 *    颜色换算，避免再把假设掺进来。
 */
amr_rc_t amr_dmx_build_pos_frame(const amr_dmx_cfg_t *cfg, unsigned strip,
                                 uint8_t *out, unsigned cap, unsigned *out_len)
{
    unsigned i;
    unsigned max_ch = 0u;
    unsigned n_ch;

    if ((cfg == NULL) || (out == NULL) || (out_len == NULL)) {
        return AMR_ERR_PARAM;
    }
    if (cap < AMR_DMX_FRAME_LEN) {
        return AMR_ERR_PARAM;
    }
    if (strip >= AMR_DMX_LAMPS) {
        return AMR_ERR_PARAM;
    }

    for (i = 0u; i < AMR_DMX_LAMPS; i++) {
        unsigned end_ch;

        if (cfg->start_ch[i] < 1u) {
            continue;
        }
        end_ch = (unsigned)cfg->start_ch[i] + 3u;
        if (end_ch > AMR_DMX_CHANNELS) {
            return AMR_ERR_PARAM;
        }
        if (end_ch > max_ch) {
            max_ch = end_ch;
        }
    }

    n_ch = max_ch + (unsigned)cfg->tail_channels;
    if (n_ch < AMR_DMX_CH_MIN) {
        n_ch = AMR_DMX_CH_MIN;
    }
    if (n_ch > AMR_DMX_CHANNELS) {
        n_ch = AMR_DMX_CHANNELS;
    }

    (void)memset(out, 0, n_ch + 1u);
    out[0] = AMR_DMX_START_CODE;

    if (cfg->start_ch[strip] >= 1u) {
        /* 整条 4 通道都给 255：不解读颜色，只为让这一条明显地亮起来 */
        (void)memset(&out[1u + cfg->start_ch[strip] - 1u], 0xFF, 4u);
    }

    *out_len = n_ch + 1u;
    return AMR_OK;
}
