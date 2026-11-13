/**
 * @file    log_service.c
 * @brief   事件日志环形缓冲实现（纯 C，可在 PC 上单测）。
 *
 * 本文件**不得**包含 FreeRTOS / HAL / LwIP 头（见 firmware/CMakeLists.txt
 * 对 amr_core 的约束）。设计约束见 interfaces/log_service.h。
 */
#include "log_service.h"

#include "critical.h"
#include "trace_history.h"

/* ------------------------------------------------------------------ */
/* 静态存储                                                            */
/*                                                                     */
/* 运行期不碰堆：容量编译期定死。单测会断言 AMR_LOG_CAPACITY 与实际      */
/* 数组长度一致，防止有人只改了其中一个。                                */
/* ------------------------------------------------------------------ */

static amr_log_entry_t s_buf[AMR_LOG_CAPACITY];

/** 下一个要写的槽位（也是"最旧一条"的位置）。 */
static uint16_t s_head;

/** 已写入的条数，上限 AMR_LOG_CAPACITY。== CAPACITY 表示已满。 */
static uint16_t s_used;

/** 累计写入条数（含被覆盖的），饱和在 UINT32_MAX。 */
static uint32_t s_count;

/** 因满而被丢弃的条数。 */
static uint32_t s_overwritten;

/* ------------------------------------------------------------------ */
/* 内部：取某条（调用方负责持锁）                                       */
/* ------------------------------------------------------------------ */

/**
 * @brief 按"新旧"索引定位到真实槽位。
 *
 * idx=0 是最新一条。最新一条位于 head-1（head 指向下一个待写槽）。
 */
static bool slot_of(uint32_t idx, uint16_t *out_slot)
{
    if (idx >= (uint32_t)s_used) {
        return false;   /* 越界（含空缓冲） */
    }

    /* 先算"从最新往回数 idx 个"的偏移，再加 CAPACITY 保证无符号不下溢。 */
    const uint32_t back = idx + 1u;
    const uint32_t slot = ((uint32_t)s_head + AMR_LOG_CAPACITY - back)
                          % AMR_LOG_CAPACITY;

    *out_slot = (uint16_t)slot;
    return true;
}

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */

void amr_log_init(void)
{
    amr_critical_enter();

    s_head = 0u;
    s_used = 0u;
    s_count = 0u;
    s_overwritten = 0u;

    amr_critical_exit();
}

/* ------------------------------------------------------------------ */
/* 写                                                                  */
/* ------------------------------------------------------------------ */

void amr_log_write(amr_time_us_t stamp, amr_log_level_t level, uint16_t code,
                   uint32_t a, uint32_t b)
{
    amr_log_entry_t *e;

    amr_critical_enter();

    e = &s_buf[s_head];

    /* 时刻由调用方给出，本模块不读任何时钟 ——
       log_service 是纯逻辑模块，不依赖平台（这正是它能上 PC 单测的原因）。 */
    e->stamp = stamp;
    e->a     = a;
    e->b     = b;
    e->code  = code;
    e->level = (uint8_t)level;
    e->rsv   = 0u;

    s_head = (uint16_t)((s_head + 1u) % AMR_LOG_CAPACITY);

    if (s_used < (uint16_t)AMR_LOG_CAPACITY) {
        s_used++;
    } else {
        /* 已满：刚写的位置覆盖了最旧的一条。**丢了多少必须记着** ——
           否则"日志看起来很正常"会变成假象（见头文件）。 */
        if (s_overwritten < UINT32_MAX) {
            s_overwritten++;
        }
    }

    if (s_count < UINT32_MAX) {
        s_count++;
    }

    const uint32_t payload[4]={code,(uint32_t)level,a,b};
    amr_trace_record(AMR_TRACE_EVENT,payload,sizeof(payload),stamp);
    if(level>=AMR_LOG_ERROR)amr_trace_freeze(AMR_TRACE_FAULT,payload,sizeof(payload),stamp);

    amr_critical_exit();
}

/* ------------------------------------------------------------------ */
/* 读                                                                  */
/* ------------------------------------------------------------------ */

uint32_t amr_log_count(void)
{
    uint32_t v;

    amr_critical_enter();
    v = s_count;
    amr_critical_exit();

    return v;
}

uint32_t amr_log_overwritten(void)
{
    uint32_t v;

    amr_critical_enter();
    v = s_overwritten;
    amr_critical_exit();

    return v;
}

bool amr_log_get(uint32_t idx, amr_log_entry_t *out)
{
    uint16_t slot;
    bool ok;

    if (out == NULL) {
        return false;
    }

    amr_critical_enter();

    ok = slot_of(idx, &slot);
    if (ok) {
        *out = s_buf[slot];
    }

    amr_critical_exit();

    return ok;
}

bool amr_log_latest(amr_log_entry_t *out)
{
    /* idx=0 即最新。空缓冲时 slot_of 会返回 false。 */
    return amr_log_get(0u, out);
}
