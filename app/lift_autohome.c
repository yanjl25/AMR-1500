/**
 * @file    lift_autohome.c
 * @brief   顶升上电自动 HOME 调度实现 —— 契约见 interfaces/lift_autohome.h。
 *
 * 本文件刻意保持"薄"：判据是一个纯函数，状态迁移只有三行。所有回零动作
 * （寻边→退出→细寻→停车确认→保持）都由 mechanism_action 内核完成，这里
 * **不重复任何一条**——两套回零逻辑必然漂移，而顶升带重力，错了会砸东西。
 */
#include "lift_autohome.h"

void amr_lift_autohome_init(lift_autohome_t *a, uint32_t boot_generation)
{
    if (a == NULL) { return; }
    a->state           = AMR_LIFT_AUTOHOME_WAITING;
    a->started         = false;
    a->homed           = false;
    a->boot_generation = boot_generation;
    a->action_id       = 0u;
    a->reason          = MECHANISM_REASON_NONE;
}

void amr_lift_autohome_rearm(lift_autohome_t *a)
{
    if (a == NULL) { return; }
    /* 重新武装只清"已发起"，不清 homed —— 原点是否有效是内核与现场的事实。 */
    a->state   = AMR_LIFT_AUTOHOME_WAITING;
    a->started = false;
    a->action_id = 0u;
    a->reason    = MECHANISM_REASON_NONE;
}

bool amr_lift_autohome_ready(const lift_autohome_inputs_t *in)
{
    if (in == NULL) { return false; }
    /* 顺序即诊断顺序：第一条不成立的就是最该先看的原因。
       把 confirmed 放最后：它之前任一条不过， confirm 了也不该动。 */
    return in->safety_ok
        && in->motion_allowed
        && in->bms_ok
        && in->motor_ready
        && in->feedback_ok
        && in->params_measured
        && in->online
        && in->confirmed;
}

amr_rc_t amr_lift_autohome_build(lift_autohome_t *a,
                                 const lift_autohome_inputs_t *in,
                                 mechanism_action_request_t *out)
{
    if ((a == NULL) || (in == NULL) || (out == NULL)) { return AMR_ERR_PARAM; }

    /* 已发起过就不再构造：自动 HOME 的唯一一次机会不含"反复试"。 */
    if (a->started) { return AMR_ERR_STATE; }
    if (a->state != AMR_LIFT_AUTOHOME_WAITING) { return AMR_ERR_STATE; }
    if (!amr_lift_autohome_ready(in)) { return AMR_ERR_STATE; }

    out->op               = MECHANISM_HOME;
    out->action_id        = AMR_LIFT_AUTOHOME_ACTION_ID;
    out->boot_generation  = a->boot_generation;
    out->cancel_action_id = 0u;
    out->target           = 0;   /* HOME 不使用目标位置 */
    out->speed_limit      = AMR_LIFT_AUTOHOME_SPEED_UM_S;
    out->accepted_at      = in->now;
    out->timeout_us       = AMR_LIFT_AUTOHOME_TIMEOUT_US;

    a->started   = true;
    a->state     = AMR_LIFT_AUTOHOME_RUNNING;
    a->action_id = out->action_id;
    return AMR_OK;
}

void amr_lift_autohome_observe(lift_autohome_t *a,
                               const mechanism_action_status_t *action)
{
    if ((a == NULL) || (action == NULL)) { return; }

    /* boot_generation 不一致说明这是上一轮启动的状态，**什么都不要改** ——
       homed 的透传也必须排在这次校验之后，否则旧轮的 true 会污染新轮。 */
    if (action->boot_generation != a->boot_generation) { return; }

    a->homed = action->homed;

    /* 内核受理失败：机会同样用掉，不能回到 WAITING 反复重建。 */
    if (action->result == MECHANISM_REJECTED) {
        a->state  = AMR_LIFT_AUTOHOME_DONE;
        a->reason = action->reason;
        return;
    }

    if ((action->result == MECHANISM_SUCCEEDED)
        || (action->result == MECHANISM_CANCELED)
        || (action->result == MECHANISM_FAILED)) {
        a->state  = AMR_LIFT_AUTOHOME_DONE;
        a->reason = (action->result == MECHANISM_SUCCEEDED)
                    ? MECHANISM_REASON_NONE : action->reason;
        return;
    }

    /* ACCEPTED / 其它中间态：保持在 RUNNING。 */
    if (a->state == AMR_LIFT_AUTOHOME_RUNNING) { return; }
}
