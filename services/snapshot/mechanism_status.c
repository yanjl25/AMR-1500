#include "mechanism_status.h"
#include "safety_status.h"
#include <string.h>

static bool fresh(amr_time_us_t now, amr_time_us_t stamp, amr_time_us_t ttl)
{
    return amr_time_reached(now, stamp) && amr_time_diff(now, stamp) < ttl;
}

static void axis(const amr_motor_status_t *m, amr_time_us_t now,
                 state_mechanism_axis_t *out)
{
    /* 故障码读取目前为历史诊断；不可把历史603F当成当前故障码。
       FFFF = 设备层FAULT，FFFE = 当前状态字故障位；详情见接口文档。 */
    if (m == NULL || !m->online ||
        !fresh(now, m->last_alive, AMR_MOTOR_ALIVE_TIMEOUT_US)) { return; }
    if (m->state == AMR_MOTOR_ST_FAULT) {
        out->status_valid = true;
        out->state = 4u;
        out->fault_code = 0xffffu;
    } else if (!m->sw_seen || !fresh(now, m->last_sw, 1500000u)) {
        return;
    } else if ((m->status_word & 8u) != 0u) {
        out->status_valid = true;
        out->state = 4u;
        out->fault_code = 0xfffeu;
    } else if (m->state == AMR_MOTOR_ST_READY && m->fb_seen &&
               fresh(now, m->last_fb, 500000u)) {
        out->status_valid = true;
        /* 只依据实际速度，不依据命令或使能位推断运动。 */
        out->state = m->velocity == 0 ? 1u : 2u;
    }
    /* 没有回零状态机与可信零点，position_valid / homed 保持false。 */
}

void amr_mechanism_status_capture(const amr_motor_status_t *lift,
                                  const amr_motor_status_t *rotate,
                                  amr_time_us_t now, state_mechanism_t *out)
{
    if (out == NULL) { return; }
    memset(out, 0, sizeof(*out));
    axis(lift, now, &out->lift);
    axis(rotate, now, &out->rotate);
    out->sampled = true;
    out->stamp = now;
}

void amr_mechanism_status_view(const state_mechanism_t *source,
                               const state_safety_t *safety,
                               amr_time_us_t now, state_mechanism_t *out)
{
    if (out == NULL) { return; }
    memset(out, 0, sizeof(*out));
    if (source != NULL && source->sampled && fresh(now, source->stamp, 100000u)) {
        *out = *source;
    }
    /* 限位直接来自SafetyTask快照：与电机通信及机构采样有效期无关。
       IN03方向未定义，旋转bit2/3不标为有效；IN02不表示已回零。 */
    out->limit_bits = 0u;
    out->limit_valid_bits = 0u;
    if (amr_safety_status_valid(safety, now)) {
        out->limit_bits = safety->di_bits & 3u;
        out->limit_valid_bits = 3u;
    }
}
