/**
 * @file    di_filter.c
 * @brief   单路开关量输入的软件消抖实现（纯 C，可在 PC 上单测）。
 *
 * 本文件**不得**包含 FreeRTOS / HAL / LwIP 头（见 firmware/CMakeLists.txt
 * 对 amr_core 的约束）。算法与设计取舍见 interfaces/di_filter.h 的文件头。
 */
#include "di_filter.h"

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */

void amr_di_filter_init(amr_di_filter_t *f, bool initial, uint16_t need,
                        bool fail_safe, uint16_t window_len, uint16_t edge_limit)
{
    if (f == NULL) {
        return;
    }

    f->stable   = initial;
    f->cand     = initial;
    f->count    = 0u;
    f->last_raw = initial;
    f->edges    = 0u;
    f->window   = 0u;
    f->forced   = false;
    f->fail_safe = fail_safe;

    /* 三个门限都做下界保护，理由各自不同：
       need=0         -> 每次采样都立即翻转，等于没有消抖；
       window_len=0   -> 窗口永远结束不了，失稳检测形同虚设；
       edge_limit=0   -> edges >= 0 恒成立，会永久判定为失稳。 */
    f->need       = (need > 0u) ? need : 1u;
    f->window_len = (window_len > 0u) ? window_len : 1u;
    f->edge_limit = (edge_limit > 0u) ? edge_limit : 1u;
}

/* ------------------------------------------------------------------ */
/* 单步                                                                */
/* ------------------------------------------------------------------ */

bool amr_di_filter_step(amr_di_filter_t *f, bool raw)
{
    if (f == NULL) {
        return false;
    }

    /* ---- 1. 边沿统计（失稳检测）----
       独立于消抖主路径：只关心"电平变了多少次"，不关心变成了什么。 */
    if (raw != f->last_raw) {
        if (f->edges < UINT16_MAX) {
            f->edges++;
        }
    }
    f->last_raw = raw;

    if (f->window < UINT16_MAX) {
        f->window++;
    }
    if (f->window >= f->window_len) {
        /* 窗口结束：把本窗口的边沿数变成失稳判定，然后清零开新窗口。
           判定结果在整个下一窗口内保持有效 —— 这给了它一个自然的
           最短持续时间，不会一闪而过。 */
        f->forced = (f->edges >= f->edge_limit);
        f->edges  = 0u;
        f->window = 0u;
    }

    /* ---- 2. 一致计数消抖 ---- */
    if (raw == f->stable) {
        f->cand  = f->stable;
        f->count = 0u;
    } else if (raw != f->cand) {
        /* 换了个新值，前面的累计不算数 —— 抗毛刺的关键：
           抖动的信号永远凑不满连续 need 次。 */
        f->cand  = raw;
        f->count = 1u;
    } else if (f->count < UINT16_MAX) {
        f->count++;
    }

    if (f->count >= f->need) {
        /* count 达到门限即翻转。第一次不同就已计入 count=1，所以
           "连续 need 次"恰好需要 need 次采样，不会多一次。 */
        f->stable = f->cand;
        f->count  = 0u;
    }

    /* ---- 3. 失效保护覆盖 ----
       注意 stable 仍在正常跟踪，只是**对外输出**被替换。这样一旦输入
       恢复正常，下一个窗口 forced 清零后立刻回到真实状态，不需要额外的
       恢复逻辑。 */
    if (f->forced) {
        return f->fail_safe;
    }
    return f->stable;
}
