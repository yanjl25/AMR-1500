/**
 * @file    amr_types.h
 * @brief   全系统公共类型与常量 —— L0～L6 之间唯一的类型来源。
 *
 * 设计约定（见 DEVELOPMENT_GUIDE.md 5.2 / 5.6 / 11.1）：
 *   - 控制/驱动物理量采用定点整数；ROS SI编解码边界允许double，
 *     须校验并换算后交给控制层，不把浮点命令直接送驱动；
 *   - 所有对外函数返回 amr_rc_t，不得用 0/1 表意；
 *   - 时间差比较一律用无符号回绕安全写法。
 *
 * 本文件只允许出现声明与纯数据结构，不得含实现、不得反向依赖上层。
 */
#ifndef AMR_TYPES_H
#define AMR_TYPES_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ------------------------------------------------------------------ */
/* 时间基                                                              */
/* ------------------------------------------------------------------ */

/** 系统时基，单位微秒。由 platform 层单调递增维护，回绕周期约 71 分钟。 */
typedef uint32_t amr_time_us_t;

/* ------------------------------------------------------------------ */
/* 物理量（定点整数，单位写进类型名）                                  */
/* ------------------------------------------------------------------ */

typedef int32_t amr_mm_s_t;    /**< 线速度，mm/s              */
typedef int32_t amr_mrad_s_t;  /**< 角速度，mrad/s            */
typedef int32_t amr_mm_t;      /**< 长度，mm                  */
typedef int32_t amr_mrad_t;    /**< 角度，mrad                */
typedef int32_t amr_mv_t;      /**< 电压，mV                  */
typedef int32_t amr_ma_t;      /**< 电流，mA                  */
typedef int32_t amr_mdegc_t;   /**< 温度，0.001 °C            */

/* ------------------------------------------------------------------ */
/* 返回码                                                              */
/* ------------------------------------------------------------------ */

typedef enum {
    AMR_OK            =  0,
    AMR_ERR_PARAM     = -1,  /**< 入参非法（空指针、越界、量纲不符） */
    AMR_ERR_STATE     = -2,  /**< 当前状态不允许该操作              */
    AMR_ERR_TIMEOUT   = -3,
    AMR_ERR_IO        = -4,
    AMR_ERR_NOT_READY = -5,  /**< 依赖尚未就绪（如未使能）          */
    AMR_ERR_RANGE     = -6,  /**< 数值超量程                        */
    AMR_ERR_CRC       = -7,
    AMR_ERR_FAULT     = -8,  /**< 存在未清除的故障                  */
    AMR_ERR_UNSUPPORTED = -9,
    AMR_ERR_BUSY      = -10
} amr_rc_t;

/* ------------------------------------------------------------------ */
/* 快照有效性                                                          */
/* ------------------------------------------------------------------ */

/**
 * @brief 快照有效性标记。
 *
 * 快照**禁止裸读**：读者必须先确认 seq 非零且未过期，否则按「无有效命令」
 * 处理。valid_until 用绝对时刻而非剩余时长，便于单写入者一次性发布。
 */
typedef struct {
    uint32_t      seq;          /**< 发布序号，从 1 开始；0 表示从未写入 */
    amr_time_us_t stamp;        /**< 发布时刻                          */
    amr_time_us_t valid_until;  /**< 过期时刻；= 0 表示永不过期         */
} amr_validity_t;

/**
 * @brief 判断快照在 now 时刻是否仍然有效。
 *
 * 回绕安全：用有符号差值比较，系统连续运行跨过 71 分钟回绕点仍正确。
 */
static inline bool amr_validity_ok(const amr_validity_t *v, amr_time_us_t now)
{
    if (v->seq == 0u) {
        return false;
    }
    if (v->valid_until == 0u) {
        return true;
    }
    return (int32_t)(v->valid_until - now) > 0;
}

/**
 * @brief 判断时间点 a 是否已到达时间点 b（回绕安全）。
 */
static inline bool amr_time_reached(amr_time_us_t now, amr_time_us_t deadline)
{
    return (int32_t)(now - deadline) >= 0;
}

/**
 * @brief 两个时间点之差，单位 us（回绕安全）。
 */
static inline amr_time_us_t amr_time_diff(amr_time_us_t now, amr_time_us_t since)
{
    return (amr_time_us_t)(now - since);
}

/* ------------------------------------------------------------------ */
/* 量程限制辅助                                                        */
/* ------------------------------------------------------------------ */

/** 把 v 限制到 [lo, hi] 区间内。 */
static inline int32_t amr_clamp_i32(int32_t v, int32_t lo, int32_t hi)
{
    if (v < lo) {
        return lo;
    }
    if (v > hi) {
        return hi;
    }
    return v;
}

#endif /* AMR_TYPES_H */
