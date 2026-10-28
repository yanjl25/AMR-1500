/**
 * @file    chassis_control.c
 * @brief   底盘差速解算与里程计（接口说明见 chassis_control.h）。
 *
 * 本文件**不含任何 IO、不含 float、不做动态分配** —— 因此它同时能在 STM32 与
 * 主机上编译，也就能把"差速与里程计"这类最容易算错的东西拿去单测（§12.1 第 1 类）。
 */

#include "chassis_control.h"

/* ---------------------------------------------------------------------------
 * ⚠️ **侧符号表**
 *
 * | 下标 | 轮 | 节点 | **前进 = 指令符号** |
 * | --- | --- | --- | --- |
 * | 0 | 左轮 | `node1` | **负** |
 * | 1 | 右轮 | `node2` | **正** |
 *
 * 依据：can-protocol.md **§6.3.6**（2026-10-08 台架实测判定）——
 *   两台同号 ⇒ 两轮同向 ⇒ 车原地转 ⇒ 前进必须反号 ⇒ 镜像安装成立。
 *
 * ⚠️ 这张表要**作用两次**：下发时（把"前进为正"翻译成各自的符号）、
 *    回读时（把各自的位置翻译回"前进为正"）。只作用一次 ⇒ 符号错两次 ⇒
 *    现场表现是"**车往前走、里程计倒退**"（§6.2 点名的那个坑）。
 * --------------------------------------------------------------------------- */
static const int32_t s_side_sign[AMR_CHASSIS_WHEELS] = { -1, +1 };

/**
 * `2π × 1000`：整数运算用的近似（6283.185 → 6283，相对误差 3e-5）。
 *
 * ⚠️ 这个误差在里程计尺度上**可忽略**（走 1 km 只差约 3 cm），换来的是全整数
 *    运算 —— 与"跨层接口禁 float"（§11.1）一致。
 */
#define AMR_TWO_PI_MILLI  AMR_CHASSIS_TWO_PI_MILLI

/* ---------------------------------------------------------------------------
 * 模块状态（单写入者：本模块；其它层只读快照）
 * --------------------------------------------------------------------------- */

static amr_chassis_params_t s_params;

static bool    s_last_valid;                          /**< 是否已建立位置基准 */
static int32_t s_last_inc[AMR_CHASSIS_WHEELS];

/** 按符号表折算后的**累计**位置（电机轴 inc）。 */
static int64_t s_odom_inc_phys[AMR_CHASSIS_WHEELS];

static int32_t s_odom_rev_milli[AMR_CHASSIS_WHEELS];  /**< 累计转数 ×1000 */
static int64_t s_odom_dist_um;                        /**< 累计距离，微米 */
static int64_t s_odom_theta_urad;                     /**< 累计转角，微弧度 */
static bool    s_odom_distance_ready;                 /**< 距离有效（需半径 + 减速比） */
static bool    s_odom_turn_ready;                     /**< 转角有效（还需轮距） */

/* =========================================================================== */
/* 参数                                                                        */
/* =========================================================================== */

void amr_chassis_init(void)
{
    s_params.wheel_radius = 0;
    s_params.track_width  = 0;
    s_params.gear_num     = 0u;
    s_params.gear_den     = 0u;
    s_params.measured     = false;

    amr_chassis_odom_reset();
}

amr_rc_t amr_chassis_set_params(const amr_chassis_params_t *p)
{
    if (p == NULL) {
        return AMR_ERR_PARAM;
    }

    /* 只在"声称已实测"时才校验数值 —— 未实测时允许留空，
       这样上电初始状态（全 0 + measured=false）本身是合法的。

       ⚠️ `track_width == 0` 是**合法**的，含义是"尚未量到"：直行解算与距离
       里程计不用它，不该跟着一起被禁掉。但**负数**没有意义，仍然拒绝。 */
    if (p->measured) {
        if ((p->wheel_radius <= 0) || (p->track_width < 0) ||
            (p->gear_num == 0u) || (p->gear_den == 0u)) {
            return AMR_ERR_PARAM;
        }
    }

    s_params = *p;
    return AMR_OK;
}

void amr_chassis_get_params(amr_chassis_params_t *out)
{
    if (out != NULL) {
        *out = s_params;
    }
}

bool amr_chassis_params_ready(void)
{
    return s_params.measured;
}

/* =========================================================================== */
/* 解算                                                                        */
/* =========================================================================== */

/**
 * @brief 整车极限对应的**单侧目标值上界**（驱动器单位）。
 *
 * 单侧最大线速度 = v_max + ω_max × 轮距 / 2（转弯时外侧更快），
 * 再用与下面同一套换算走到驱动器单位。
 *
 * ⚠️ 存在的理由（2026-10-08 台架实测）：幅值限幅的上界**必须由整车限速算出来**，
 *    不能拿"别人抓包里出现过的最大值"当常量。曾经用 717,088（原厂慢速操作时的
 *    峰值）当上界，结果 `100 mm/s` 被悄悄压到 28.6 mm/s —— 车"能动"，
 *    每一处代码看起来都对，只是永远跑不到该有的速度。
 */
static int64_t side_drive_limit(void)
{
    const int64_t side_mm_s = (int64_t)AMR_CHASSIS_MAX_LINEAR_MM_S
        + (((int64_t)AMR_CHASSIS_MAX_ANGULAR_MRAD_S
            * (int64_t)s_params.track_width) / 2000);
    const int64_t num = side_mm_s * 60
                      * (int64_t)s_params.gear_num
                      * (int64_t)AMR_CHASSIS_INC_PER_RPM * 1000;
    const int64_t den = (int64_t)AMR_TWO_PI_MILLI
                      * (int64_t)s_params.wheel_radius
                      * (int64_t)s_params.gear_den;

    return (den != 0) ? (num / den) : 0;
}

/**
 * @brief 幅值限幅：**等比缩放**，保持左右轮速比。
 *
 * ⚠️ 各自截断（每台单独 clamp）会**改变左右轮速比**，也就是悄悄改变转弯半径 ——
 *    那类偏差最难发现：车能走、能转，只是弧线不对，不量就看不出来。
 */
static void limit_proportional(const int64_t raw[AMR_CHASSIS_WHEELS],
                               int32_t       out[AMR_CHASSIS_WHEELS],
                               int64_t       limit)
{
    int64_t  max_abs = 0;
    unsigned i;

    for (i = 0u; i < AMR_CHASSIS_WHEELS; i++) {
        const int64_t abs_v = (raw[i] < 0) ? -raw[i] : raw[i];

        if (abs_v > max_abs) {
            max_abs = abs_v;
        }
    }

    for (i = 0u; i < AMR_CHASSIS_WHEELS; i++) {
        if ((limit > 0) && (max_abs > limit)) {
            out[i] = (int32_t)((raw[i] * limit) / max_abs);
        } else {
            out[i] = (int32_t)raw[i];
        }
    }
}

/** @brief 取侧符号（暴露给单测，避免测试里把符号表再抄一遍）。 */
int32_t amr_chassis_side_sign(unsigned side)
{
    return (side < AMR_CHASSIS_WHEELS) ? s_side_sign[side] : 0;
}

amr_rc_t amr_chassis_twist_to_drive(const cmd_chassis_t *cmd,
                                    int32_t out_drive[AMR_CHASSIS_WHEELS])
{
    int64_t  side_mm_s[AMR_CHASSIS_WHEELS];
    int64_t  raw[AMR_CHASSIS_WHEELS];
    int32_t  v;
    int32_t  w;
    unsigned i;

    if ((cmd == NULL) || (out_drive == NULL)) {
        return AMR_ERR_PARAM;
    }

    /* ⚠️ 参数未实测 ⇒ **明确拒绝**，而不是"按 0 算"。
       "拿 TBD 算出来的数"看着像数、其实是错的 —— 那比直接报错危险得多。 */
    if (!s_params.measured) {
        return AMR_ERR_STATE;
    }

    /* ---- 整车限幅（先夹住意图，再做解算） ---- */
    v = cmd->linear;
    w = cmd->angular;

    if (v >  AMR_CHASSIS_MAX_LINEAR_MM_S)    { v =  AMR_CHASSIS_MAX_LINEAR_MM_S;    }
    if (v < -AMR_CHASSIS_MAX_LINEAR_MM_S)    { v = -AMR_CHASSIS_MAX_LINEAR_MM_S;    }
    if (w >  AMR_CHASSIS_MAX_ANGULAR_MRAD_S) { w =  AMR_CHASSIS_MAX_ANGULAR_MRAD_S; }
    if (w < -AMR_CHASSIS_MAX_ANGULAR_MRAD_S) { w = -AMR_CHASSIS_MAX_ANGULAR_MRAD_S; }

    /* ⚠️ **转弯必须要轮距**；没量到就明确拒绝这一条，而不是拿 0 当轮距去算 ——
       轮距 0 会让"两侧速度差"变成 0（看似在转、实际两轮同速），
       或者更糟：把它当半径用会得到发散的轮速。两种都是"看着像数"的错。
       ⚠️ 注意**只挡转弯**：ω=0 的直行不需要轮距，照常放行
          —— 门禁不该比它保护的判据更粗。 */
    if ((w != 0) && (s_params.track_width <= 0)) {
        return AMR_ERR_STATE;
    }

    /* ---- 差速解算 ----
       ω>0 是逆时针：车向左转 ⇒ **左轮减速、右轮加速**。
       两侧速度差 = ω(rad/s) × 轮距(mm)，每侧各占一半。
       定点形式：ω 用 mrad/s ⇒ 半量 = ω × 轮距 / 2000（mm/s）。 */
    {
        const int64_t half = ((int64_t)w * (int64_t)s_params.track_width) / 2000;

        side_mm_s[AMR_CHASSIS_LEFT]  = (int64_t)v - half;
        side_mm_s[AMR_CHASSIS_RIGHT] = (int64_t)v + half;
    }

    /* ---- 物理量 → 驱动器单位 ----
       轮周长 = 2πr；轮转速 = v / 轮周长；电机转速 = 轮转速 × 减速比；
       驱动器单位 = 电机 rpm × INC_PER_RPM。

       drive = v_mm_s × 60 × gear_num × INC_PER_RPM × 1000
             / (TWO_PI_MILLI × r_mm × gear_den)
       （分子里的 1000 来自 2π 的定点表示） */
    for (i = 0u; i < AMR_CHASSIS_WHEELS; i++) {
        const int64_t num = side_mm_s[i] * 60
                          * (int64_t)s_params.gear_num
                          * (int64_t)AMR_CHASSIS_INC_PER_RPM * 1000;
        const int64_t den = (int64_t)AMR_TWO_PI_MILLI
                          * (int64_t)s_params.wheel_radius
                          * (int64_t)s_params.gear_den;

        raw[i] = (den != 0) ? (num / den) : 0;

        /* 镜像映射：把"前进为正"翻译成各自的符号（**这一步不能漏**） */
        raw[i] *= (int64_t)s_side_sign[i];
    }

    limit_proportional(raw, out_drive, side_drive_limit());
    return AMR_OK;
}

amr_rc_t amr_chassis_set_drive(const int32_t drive[AMR_CHASSIS_WHEELS],
                               int32_t       out_drive[AMR_CHASSIS_WHEELS])
{
    int64_t raw[AMR_CHASSIS_WHEELS];

    if ((drive == NULL) || (out_drive == NULL)) {
        return AMR_ERR_PARAM;
    }

    /* ⚠️ 这条跳过物理量换算（只给台架用），但**镜像映射与幅值限幅一步都不能省** ——
       这两条与单位无关：符号错了轮子就往反方向转，幅值超了驱动器不认。 */
    raw[AMR_CHASSIS_LEFT]  = (int64_t)drive[AMR_CHASSIS_LEFT]
                           * (int64_t)s_side_sign[AMR_CHASSIS_LEFT];
    raw[AMR_CHASSIS_RIGHT] = (int64_t)drive[AMR_CHASSIS_RIGHT]
                           * (int64_t)s_side_sign[AMR_CHASSIS_RIGHT];

    /* 台架路径没有整车意图可依据 ⇒ 用驱动器自身的上限（见头文件里的更正说明） */
    limit_proportional(raw, out_drive, AMR_CHASSIS_DRIVE_LIMIT);
    return AMR_OK;
}

/* =========================================================================== */
/* 里程计                                                                      */
/* =========================================================================== */

void amr_chassis_odom_reset(void)
{
    unsigned i;

    for (i = 0u; i < AMR_CHASSIS_WHEELS; i++) {
        s_last_inc[i]       = 0;
        s_odom_inc_phys[i]  = 0;
        s_odom_rev_milli[i] = 0;
    }

    s_last_valid          = false;
    s_odom_dist_um        = 0;
    s_odom_theta_urad     = 0;
    s_odom_distance_ready = false;
    s_odom_turn_ready     = false;
}

void amr_chassis_odom_update(const int32_t pos_inc[AMR_CHASSIS_WHEELS],
                             amr_time_us_t now)
{
    int64_t  travel_um[AMR_CHASSIS_WHEELS];
    unsigned i;

    (void)now;   /* 本版不产出速度；时间参数留给将来做速度估计 */

    if (pos_inc == NULL) {
        return;
    }

    if (!s_last_valid) {
        for (i = 0u; i < AMR_CHASSIS_WHEELS; i++) {
            s_last_inc[i] = pos_inc[i];
        }
        s_last_valid = true;
        return;                     /* 第一拍只建立基准，不产生位移 */
    }

    for (i = 0u; i < AMR_CHASSIS_WHEELS; i++) {
        /* ⚠️ 位置是 int32 且**会回绕**（驱动器自己的计数环），差值必须按
           "环上最短距离"解释：两个**无符号**数相减再转回有符号，正是这个语义。
           直接在有符号域里相减，会在回绕点给出错误的大数。 */
        const int32_t delta = (int32_t)((uint32_t)pos_inc[i] - (uint32_t)s_last_inc[i]);

        s_last_inc[i] = pos_inc[i];

        /* ⚠️ **回读也要过同一张符号表**（与下发互为镜像）。
           漏掉这一句 ⇒ 符号错两次 ⇒ "车往前走、里程计倒退"。 */
        s_odom_inc_phys[i] += (int64_t)s_side_sign[i] * (int64_t)delta;
    }

    /* ⚠️ 这里是**电机侧**转数（除的是编码器每转增量，**不除减速比**）——
       所以它在"参数未实测"时也有效。字段名已按实改为 `motor_rev_milli`。 */
    for (i = 0u; i < AMR_CHASSIS_WHEELS; i++) {
        s_odom_rev_milli[i] = (int32_t)((s_odom_inc_phys[i] * 1000)
                                        / (int64_t)AMR_CHASSIS_INC_PER_REV);
    }

    /* ⚠️ 距离与转角**分开判**：距离只要轮半径 + 减速比；转角**还要轮距**。
       "缺一项就整体禁用"会把本来能做的直行里程计一起挡掉。 */
    s_odom_distance_ready = s_params.measured;
    s_odom_turn_ready     = s_params.measured && (s_params.track_width > 0);

    if (!s_odom_distance_ready) {
        return;                     /* 距离需要轮半径与减速比 */
    }

    for (i = 0u; i < AMR_CHASSIS_WHEELS; i++) {
        /* 弧长(µm) = inc × gear_den × TWO_PI_MILLI × r / (INC_PER_REV × gear_num)
           （2π 里那个 1/1000 与 µm↔mm 的 1000 整理后正好约掉） */
        travel_um[i] = (s_odom_inc_phys[i]
                        * (int64_t)s_params.gear_den
                        * (int64_t)AMR_TWO_PI_MILLI
                        * (int64_t)s_params.wheel_radius)
                     / ((int64_t)AMR_CHASSIS_INC_PER_REV
                        * (int64_t)s_params.gear_num);
    }

    /* 车体位移 = 两侧平均；转角 = 两侧之差 / 轮距（+ 逆时针） */
    s_odom_dist_um = (travel_um[AMR_CHASSIS_LEFT] + travel_um[AMR_CHASSIS_RIGHT]) / 2;

    if (s_odom_turn_ready) {
        s_odom_theta_urad =
            ((travel_um[AMR_CHASSIS_RIGHT] - travel_um[AMR_CHASSIS_LEFT]) * 1000)
            / (int64_t)s_params.track_width;
    }
}

void amr_chassis_odom_read(amr_chassis_odom_t *out)
{
    unsigned i;

    if (out == NULL) {
        return;
    }

    for (i = 0u; i < AMR_CHASSIS_WHEELS; i++) {
        out->motor_rev_milli[i] = s_odom_rev_milli[i];
    }

    out->distance       = (amr_mm_t)(s_odom_dist_um / 1000);
    out->theta          = (amr_mrad_t)(s_odom_theta_urad / 1000);
    out->distance_ready = s_odom_distance_ready;
    out->turn_ready     = s_odom_turn_ready;
}
