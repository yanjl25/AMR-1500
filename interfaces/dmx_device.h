/**
 * @file    dmx_device.h
 * @brief   L2 灯带设备层 —— DMX512 场景管理与帧构建（**纯逻辑，不碰硬件**）。
 *
 * 物理层（USART3 @250kbps/8N2 + Break 92µs + MAB 12µs + DMA）见 dmx_link.h。
 * 本层只负责"该发什么"，因此能在 PC 上单测。
 *
 * ── 协议背景（docs/灯带 规格书 + DMX512 协议文档）────────────────────────
 *  DMX512 是**单向广播**：主站发、灯带收，灯带**没有任何回应** ⇒
 *  不存在"读数据帧"这回事，能观测的只有"灯亮成什么样"。
 *
 *  帧结构：
 *      [Break ≥92µs 低][MAB ≥12µs 高][Start Code 0x00][通道 1..512]
 *  传输：250kbps、8N2（1 起始 + 8 数据 + 2 停止、无校验）⇒ 位 4µs、字节 44µs。
 *
 *  ⚠️ **Break 只能本地产生**（DEVELOPMENT_GUIDE 4 章）：它是"一段持续低电平"，
 *     不是数据字节，串口服务器做字节透传时必然破坏它 —— 这条链路只能用板载
 *     SP485 走 PB10 直发。
 *
 * ── 为什么"固定起始地址"这件事要特别小心 ──────────────────────────────────
 *  4 条灯带**并联在同一对 A/B 上**（整车原理图 p12：J1.15=A、J1.16=B，
 *  A3/B3 分叉到 -U5~-U8）。DMX512 是菊花链，靠**起始地址**区分节点 ⇒
 *  4 条若配成同地址就会同步变色，无法分别控制左前/右前/左后/右后。
 *  地址存在灯带内部的解码芯片里，原理图上没有 ⇒ 首版靠**上板逐个点亮反推**
 *  （见 amr_dmx_cfg_t::start_ch），实车再用写码器规整。
 */
#ifndef AMR_DMX_DEVICE_H
#define AMR_DMX_DEVICE_H

#include "amr_types.h"

/* ------------------------------------------------------------------ */
/* 常量                                                                */
/* ------------------------------------------------------------------ */

/** DMX512 一帧的通道数（不含 Start Code）。 */
#define AMR_DMX_CHANNELS      512u

/** 整帧字节数 = Start Code + 512 通道。 */
#define AMR_DMX_FRAME_LEN     (AMR_DMX_CHANNELS + 1u)

/** Start Code：0x00 = 调光数据（其它值多为厂商扩展，不可乱用）。 */
#define AMR_DMX_START_CODE    0x00u

/**
 * DMX 通道在灯带内部的排列顺序。
 *
 * ⚠️ **必须实测，规格书不给** —— WTP-DMX512X60-24V 规格书只写
 *    "SMD5050RGBW 灯珠"，没写 4 个通道的先后。
 *
 * 2026-10-10 **最终实测结论 = R,W,G,B**（三轮独立观察交叉验证，全部自洽）：
 *      第 1 槽 → 红 R        第 3 槽 → 绿 G
 *      第 2 槽 → 白 W        第 4 槽 → 蓝 B
 *
 *   依据（用**定位帧实测的位置映射** LF=5/RF=1/LR=9/RR=13 去解读三轮观察）：
 *     ①"流水灯"轮：slot1→红、slot2→白、slot3→绿、slot4→蓝 ⇒ R,W,G,B
 *     ②"单通道自检"轮：slot1→红、slot2→白、slot3→绿、slot4→蓝 ⇒ R,W,G,B
 *     ③"最终确认"轮（用本枚举 GRBW 发出、显示错位白/红/绿/蓝）：
 *        错位现象与"真值 R,W,G,B + 误用 GRBW"**完全吻合** ⇒ 反向印证 R,W,G,B
 *
 * ⚠️ **本项踩过两次坑，务必记住**：
 *   1) "逐个点亮 + 预设颜色"反推不可靠 —— 颜色先被**猜测**的顺序摆放，再拿
 *      显示结果比对，猜测若错整个比对无意义（曾推出 WGBR、RGBW 等自洽却错的结论）。
 *   2) "单通道自检"本身没问题，但**解读它必须用正确的位置映射** —— 自检帧按
 *      `start_ch` 顺序点槽，若 `start_ch` 错了（当时误设 LF=1），就会把槽位
 *      顺序读成 GRBW。位置与槽位两个未知量必须先用定位帧定住一个。
 */
typedef enum {
    AMR_DMX_CH_RGBW = 0,  /**< R,G,B,W —— 按名称推测，实测**不成立**（历史值） */
    AMR_DMX_CH_WGBR,      /**< W,G,B,R —— 2026-10-10 误判（颜色绕算所致）       */
    AMR_DMX_CH_GRBW,      /**< G,R,B,W —— 2026-10-10 误判（用错的位置映射解读） */
    AMR_DMX_CH_RWBG       /**< R,W,G,B —— 2026-10-10 三轮交叉验证，**本车默认** */
} amr_dmx_ch_order_t;

/** 灯位数量：左前 / 右前 / 左后 / 右后（对应 -U5~-U8 四条灯带）。 */
#define AMR_DMX_LAMPS         4u

/**
 * 灯位下标 —— **按车身物理位置**，**不按 DMX 通道顺序**。
 *
 * ⚠️ 两者不一致，2026-10-10 上板"逐个点亮"实测出来的：
 *      通道  1~4  → 右前        通道  9~12 → 右后
 *      通道  5~8  → 左后        通道 13~16 → 左前
 *   （4 条灯带出厂地址连续且互不重叠，但**安装位置**是乱的。）
 *   ⇒ 上层按物理位置提交颜色（"左前变红"），由 `start_ch[]` 负责落到正确通道；
 *      **绝不能**把灯位下标直接当通道偏移用。
 */
#define AMR_DMX_LAMP_LF  0u   /**< 左前 */
#define AMR_DMX_LAMP_RF  1u   /**< 右前 */
#define AMR_DMX_LAMP_LR  2u   /**< 左后 */
#define AMR_DMX_LAMP_RR  3u   /**< 右后 */

/* ------------------------------------------------------------------ */
/* 场景模型                                                            */
/* ------------------------------------------------------------------ */

/**
 * 灯效模式。⚠️ 数值**必须**与客户《AGV 声光配置手册》的 `model` 字段一致：
 *     0=常亮、1=熄灭、2=呼吸、3=闪烁
 * 因为主控 RK3576 直接透传 `light_sound.json` 里的 model 值下发
 * （见 LightCommand.msg），STM32 **不做转换** —— 一旦这里与手册编码
 * 不一致，灯效就会整体错位。
 *
 * ⚠️ 2026-10-10 修正：此枚举早前把 0/1 写反成"0=熄灭、1=常亮"，注释却声称
 *    "沿用手册取值"，两者自相矛盾（真值手册是 0=常亮、1=熄灭）。已按手册对齐，
 *    ON/OFF 的数值因此"反直觉"（0 是开、1 是关），勿再改回 —— 对齐手册优先。
 */
typedef enum {
    AMR_DMX_MODE_ON     = 0,   /**< 常亮        */
    AMR_DMX_MODE_OFF    = 1,   /**< 熄灭        */
    AMR_DMX_MODE_BREATH = 2,   /**< 呼吸（明暗交替） */
    AMR_DMX_MODE_BLINK  = 3    /**< 闪烁（快亮灭）  */
} amr_dmx_mode_t;

/**
 * 显示优先级 —— **数值越大越优先，高优先级抢占低优先级**
 * （DEVELOPMENT_GUIDE 10.3：「安全状态、充电状态和故障状态具有高于
 * 普通动画的显示优先级」）。
 */
typedef enum {
    AMR_DMX_PRIO_NORMAL  = 0,  /**< 普通动画       */
    AMR_DMX_PRIO_CHARGING = 1, /**< 充电中         */
    AMR_DMX_PRIO_SAFETY   = 2  /**< 急停/故障/安全（最高） */
} amr_dmx_priority_t;

/**
 * W（白光）通道策略。
 *
 * 灯带是 **RGBW 四通道**（规格书 WTP-DMX512X60-24V），而上位机下发的颜色是
 * **RGB888**（无白）⇒ STM32 侧必须补出 W，两种做法差别很大，必须显式选定：
 */
typedef enum {
    /**
     * 直接法：W 恒为 0，RGB 原样输出。
     * ⇒ 上什么色就显示什么色，**色准最好**（上位机配的颜色表能 1:1 复现）。
     */
    AMR_DMX_W_DIRECT = 0,
    /**
     * 分离法：W = min(R,G,B)，且 RGB 各减去该值。
     * ⇒ 纯白 (255,255,255) 变成 RGB(0,0,0)+W(255)，是**真正的白光**，
     *    且总光通量不变、能耗更低（符合规格书「白光亮时 RGB 灭」的设计意图）。
     */
    AMR_DMX_W_SPLIT
} amr_dmx_w_t;

/** 一个灯位（一条灯带）的显示参数。 */
typedef struct {
    uint8_t         r;         /**< 红 0~255    */
    uint8_t         g;         /**< 绿 0~255    */
    uint8_t         b;         /**< 蓝 0~255    */
    amr_dmx_mode_t  mode;      /**< 灯效        */
    uint8_t         freq_hz;   /**< 呼吸/闪烁频率 Hz；ON/OFF 时忽略 */
} amr_dmx_lamp_t;

/** 整场灯光（4 个灯位）。 */
typedef struct {
    amr_dmx_lamp_t lamp[AMR_DMX_LAMPS];
} amr_dmx_scene_t;

/** 静态配置 —— 通道映射与 W 策略。 */
typedef struct {
    /**
     * 每个灯位的**起始通道号（1 基）**，占 4 个通道（R,G,B,W 顺序）。
     * 下标是**物理位置**（见上方 `AMR_DMX_LAMP_*`），值才是通道号。
     *
     * 默认值 = 2026-10-10 上板实测：**左前 5 / 右前 1 / 左后 9 / 右后 13**
     * （即通道 1~4=右前、5~8=左前、9~12=左后、13~16=右后）。
     *
     * ⚠️ 换车或换灯带后**必须重跑定位**（`amr_dmx_build_pos_frame`）：
     *    每档只点亮一条灯带，观察"哪条亮"即知该灯位的通道区间。
     *    ⚠️ **不要用"逐个点亮 + 预设颜色"来定位** —— 那种方法的颜色会先被
     *    **猜测**的 `ch_order` 摆放，再拿显示结果比对，猜测若错则结论无效
     *    （2026-10-10 实际栽过：两轮观察各自自洽却互相矛盾）。
     *    ⚠️ 观察必须在**板子稳定运行**时做：2026-10-10 第一次观察时板子正因
     *    栈溢出反复复位、灯光状态混乱，得出过相反结论。复位期间的现象不作数。
     */
    uint16_t    start_ch[AMR_DMX_LAMPS];
    amr_dmx_w_t w_strategy;
    /**
     * 末尾余量通道数（默认 16）。
     *
     * 为什么帧长要"按需 + 余量"而不是恒发满 512：
     *   满帧 = 513 字节 × 44µs = **22.6ms**，而 44µs/字节（8N2）跑不掉。
     *   按需（最大使用地址 + 余量）则约 33 字节 ≈ **1.5ms**，
     *   首版因此可以用阻塞发送而不必先上 DMA。
     * ⚠️ 余量不能为 0：接收器按"本帧没提到的通道保持旧值"处理，
     *   余量给 16 是为了覆盖地址配错一两档的情况。
     */
    uint16_t    tail_channels;
    /**
     * 灯带内部 4 通道的排列顺序 —— **实测得来，见 `amr_dmx_ch_order_t`**。
     * 换灯带型号时这里必须重测（症状：颜色整体错位或红白互换）。
     */
    amr_dmx_ch_order_t ch_order;
} amr_dmx_cfg_t;

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */

/** @brief 填入默认配置（连续 16 通道 + 分离法 W）。 */
void amr_dmx_default_cfg(amr_dmx_cfg_t *cfg);

/** 主控场景租期：只允许NORMAL/CHARGING；ttl为微秒，0或超过10s拒绝。 */
amr_rc_t amr_dmx_submit_for(amr_dmx_priority_t prio, const amr_dmx_scene_t *scene,
                           amr_time_us_t now, amr_time_us_t ttl);
/** 渲染前使已过期层失效；不影响永久本地安全层。 */
void amr_dmx_expire(amr_time_us_t now);
/** 原子清除两种主控层；本地安全层保留。 */
void amr_dmx_clear_remote(void);

/**
 * @brief 场景构造便捷接口 —— 纯数据填充，无全局状态，可单测。
 *
 * 与"逐个填 `scene->lamp[i]`"等价，仅为让上层（尤其 microros 灯光回调、
 * 本地安全灯光）少写几行、少写错下标。`lamp` 越界（≥ `AMR_DMX_LAMPS`）
 * 时静默忽略 —— 这是**构造期**便捷函数，不是渲染期映射，越界说明调用方
 * 自己传错了常量，静默忽略即可（渲染期越界会由 `build_frame` 报错）。
 */

/** @brief 置整个场景为全灭（`mode=OFF`）。 */
void amr_dmx_scene_clear(amr_dmx_scene_t *scene);

/** @brief 设置单个灯位。`lamp` 越界静默忽略。 */
void amr_dmx_scene_set_lamp(amr_dmx_scene_t *scene, unsigned lamp,
                            uint8_t r, uint8_t g, uint8_t b,
                            amr_dmx_mode_t mode, uint8_t freq_hz);

/** @brief 四灯位统一设置（统一颜色/灯效的常见用法）。 */
void amr_dmx_scene_set_all(amr_dmx_scene_t *scene,
                           uint8_t r, uint8_t g, uint8_t b,
                           amr_dmx_mode_t mode, uint8_t freq_hz);

/** @brief 场景提交：按优先级分层保存，渲染时取最高优先级的有效层。 */
amr_rc_t amr_dmx_submit(amr_dmx_priority_t prio, const amr_dmx_scene_t *scene);
/** Local status scene, separate from remotely leased layers. Safety always wins.
 * override_remote=true: between SAFETY and remote CHARGING/NORMAL.
 * false: fallback only when no remote scene is active. Not cleared by reconnect. */
amr_rc_t amr_dmx_submit_local(const amr_dmx_scene_t *scene,bool override_remote);

/** @brief 清除某优先级的场景（条件恢复后交还给下一层）。 */
amr_rc_t amr_dmx_clear(amr_dmx_priority_t prio);

/** @brief 场景复位（清全部分层）。 */
void amr_dmx_reset(void);

/**
 * @brief 构建一帧完整 DMX 数据（不含 Break/MAB —— 那是物理层的事）。
 *
 * 纯函数：不吃全局状态，`now` 显式传入 ⇒ 同一输入必得同一输出，可单测。
 *
 * 帧长按"最大使用通道 + `tail_channels` 余量"计算（见 `tail_channels` 说明）。
 * `*out_len` 为**必填**，否则没法知道该往物理层发多少字节。
 *
 * @param cfg     [in]  通道映射与 W 策略
 * @param scene   [in]  要渲染的场景
 * @param now     [in]  当前时刻（决定呼吸/闪烁亮度，整数三角波 ⇒ 无浮点）
 * @param out     [out] 至少 `AMR_DMX_FRAME_LEN` 字节
 * @param cap     [in]  out 容量
 * @param out_len [out] 实际帧字节数（Start Code + 通道数）
 * @return AMR_OK / AMR_ERR_PARAM（容量不足，或 `start_ch` 映射越界）
 *
 * ⚠️ 映射越界**必须报错而不是静默跳过** —— 静默跳过的现象是"灯不亮"，
 *    而现场没有任何日志能指出是通道号写错了。
 */
amr_rc_t amr_dmx_build_frame(const amr_dmx_cfg_t *cfg,
                             const amr_dmx_scene_t *scene, amr_time_us_t now,
                             uint8_t *out, unsigned cap, unsigned *out_len);

/**
 * @brief 生成"单通道自检"帧 —— **直接写槽位，绕开 `ch_order`**。
 *
 * 一次点亮 4 条灯带，每条只把**一个**槽位置 255：
 *      第 i 条灯带（`start_ch[i]`）的槽位 `(i + shift) % 4` = 255
 * 于是"看到什么颜色"**就是**该槽位的真实身份，不含任何我方的假设 ——
 * 这是唯一能无歧义地同时定出①通道映射 ②槽位颜色顺序的办法。
 *
 * ⚠️ 2026-10-10 教训：不要用 `amr_dmx_build_frame` 生成自检帧。颜色会先被
 *    **假设**的 `ch_order` 摆放，再拿显示结果去比对，假设若错则比对无意义。
 *    前后两轮观察"各自内部自洽却互相矛盾"，根源就在这里。
 *
 * @param shift [in] 槽位轮转量，取 0~3；换一轮即可让同一条灯带点另一个槽位
 * @param out_len [out] 实际帧字节数
 */
amr_rc_t amr_dmx_build_selftest_frame(const amr_dmx_cfg_t *cfg, unsigned shift,
                                       uint8_t *out, unsigned cap, unsigned *out_len);

/**
 * @brief 生成"定位帧" —— **只点亮 `strip` 这一条灯带**（其 4 个通道全 255）。
 *
 * 用途：定出 `start_ch[]` ↔ 物理位置的对应关系。
 * 现场只需回答"这一档亮的是哪个位置"，**不需要解读颜色**。
 *
 * ⚠️ 必须"只亮一条"才能定位：4 条全亮时无法分辨谁是谁，而 2026-10-10
 *    前两轮观察里"位置"结论互相矛盾，根源就是全亮时把颜色当成了位置线索。
 *
 * @param strip [in] 灯位下标（`AMR_DMX_LAMP_*`）
 */
amr_rc_t amr_dmx_build_pos_frame(const amr_dmx_cfg_t *cfg, unsigned strip,
                                 uint8_t *out, unsigned cap, unsigned *out_len);

/**
 * @brief 取当前生效场景（各层中最优先的有效层）。
 *
 * 没有任何有效层时返回**全灭场景**（`mode = OFF`）而不是报错 ——
 * 失效安全方向：宁可灯全灭，也不要显示一个不确定的颜色。
 *
 * @return AMR_ERR_PARAM（out 为 NULL）
 */
amr_rc_t amr_dmx_active_scene(amr_dmx_scene_t *out);

#endif /* AMR_DMX_DEVICE_H */
