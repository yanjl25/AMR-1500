/**
 * @file    state_snapshot.c
 * @brief   状态快照实现（见 interfaces/state_snapshot.h）。
 *
 * 「单写入者」原则的落地方式：不给调用方开放整块写入，而是按数据块提供
 * set_* 接口，每个接口在文档里写明唯一归属的写入者。这样任何越权写入都
 * 能在 code review 时被一眼看出。
 */
#include "state_snapshot.h"
#include "critical.h"
#include <string.h>

static state_snapshot_t s_state;

void state_snapshot_init(void)
{
    amr_critical_enter();

    s_state.validity.seq         = 0u;
    s_state.validity.stamp       = 0u;
    s_state.validity.valid_until = 0u;

    s_state.fsm = FSM_INIT;
    s_state.fsm_valid = false;

    s_state.chassis.left      = 0;
    s_state.chassis.right     = 0;
    s_state.chassis.odom_x    = 0;
    s_state.chassis.odom_y    = 0;
    s_state.chassis.odom_yaw  = 0;
    memset(&s_state.velocity, 0, sizeof(s_state.velocity));

    memset(&s_state.bms, 0, sizeof(s_state.bms));

    memset(&s_state.safety, 0, sizeof(s_state.safety));

    memset(&s_state.dmx, 0, sizeof(s_state.dmx));
    memset(&s_state.mechanism, 0, sizeof(s_state.mechanism));

    s_state.last_rx_seq   = 0u;
    s_state.last_exec_seq = 0u;

    amr_critical_exit();
}

void state_snapshot_set_fsm(fsm_state_t s)
{
    if ((unsigned)s >= (unsigned)FSM_STATE_CNT) {
        return;   /* 非法状态直接丢弃，不写坏快照 */
    }

    amr_critical_enter();
    s_state.fsm = s;
    s_state.fsm_valid = true;
    amr_critical_exit();
}

void state_snapshot_set_chassis(const state_chassis_t *c)
{
    if (c == NULL) {
        return;
    }

    amr_critical_enter();
    s_state.chassis = *c;
    amr_critical_exit();
}

void state_snapshot_set_velocity(const state_drive_velocity_t *v)
{
    if (v == NULL) { return; }
    amr_critical_enter();
    s_state.velocity = *v;
    amr_critical_exit();
}

void state_snapshot_set_bms(const state_bms_t *b)
{
    if (b == NULL) { return; }
    amr_critical_enter();
    s_state.bms = *b;
    amr_critical_exit();
}

void state_snapshot_set_odometry(const state_drive_odometry_t *pose)
{
    if (pose == NULL) { return; }
    amr_critical_enter();
    s_state.odometry = *pose;
    amr_critical_exit();
}

void state_snapshot_set_safety(const state_safety_t *s)
{
    if (s == NULL) {
        return;
    }

    amr_critical_enter();
    s_state.safety = *s;
    amr_critical_exit();
}

void state_snapshot_read_bms(state_bms_t *out)
{
    if (out == NULL) { return; }
    amr_critical_enter();
    *out = s_state.bms;
    amr_critical_exit();
}

void state_snapshot_set_mechanism(const state_mechanism_t *m)
{
    if (m == NULL) { return; }
    amr_critical_enter();
    s_state.mechanism = *m;
    amr_critical_exit();
}

void state_snapshot_set_dmx(const state_dmx_t *d)
{
    if (d == NULL) {
        return;
    }

    amr_critical_enter();
    s_state.dmx = *d;
    amr_critical_exit();
}

bool state_snapshot_dmx_valid(const state_dmx_t *d, amr_time_us_t now, uint32_t *age_ms)
{
    amr_time_us_t age;
    if (age_ms != NULL) { *age_ms = UINT32_MAX; }
    if (d == NULL || !d->sampled) { return false; }
    age = amr_time_diff(now, d->stamp);
    if (age_ms != NULL) { *age_ms = age / 1000u; }
    return age < 1000000u;
}

void state_snapshot_set_seq(uint32_t last_rx, uint32_t last_exec)
{
    amr_critical_enter();

    s_state.last_rx_seq   = last_rx;
    /* 执行序号只允许单调递增，防止乱序或重复执行把进度写回去。 */
    if (last_exec > s_state.last_exec_seq) {
        s_state.last_exec_seq = last_exec;
    }

    amr_critical_exit();
}

void state_snapshot_read(state_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }

    amr_critical_enter();
    *out = s_state;
    amr_critical_exit();
}

void state_snapshot_refresh(amr_time_us_t now, amr_time_us_t ttl)
{
    amr_critical_enter();

    s_state.validity.stamp       = now;
    s_state.validity.valid_until = (ttl == 0u) ? 0u : (amr_time_us_t)(now + ttl);
    if (s_state.validity.seq >= UINT32_MAX) {
        s_state.validity.seq = 1u;
    } else {
        s_state.validity.seq++;
    }

    amr_critical_exit();
}
