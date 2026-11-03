/**
 * @file    cmd_snapshot.c
 * @brief   命令快照实现（见 interfaces/cmd_snapshot.h）。
 *
 * 选型说明：这里用**临界区**而不是 seqlock。
 * 理由是快照竞争极低（写者事件驱动、读者 5 ms 一次），屏蔽中断只有几十条
 * 指令，代价可忽略；而 seqlock 需要内存序推理，对安全相关代码不划算。
 * 简单且容易证明正确，优先于理论上的无锁性能。
 */
#include "cmd_snapshot.h"
#include "critical.h"

/* 唯一实例。禁止外部直接访问，只能经本文件的接口读写。 */
static cmd_snapshot_t s_cmd;
static cmd_tracking_t s_tracking;
static bool s_zero_stop;
static amr_time_us_t s_zero_stop_at;

static bool executable(amr_time_us_t now)
{
    if(s_cmd.validity.seq==0u || s_cmd.chassis.mode==CMD_MODE_ESTOP){return false;}
    if(s_zero_stop){return amr_time_diff(now,s_zero_stop_at)<AMR_CMD_ZERO_STOP_MAX_US;}
    return amr_validity_ok(&s_cmd.validity,now) &&
        (s_cmd.ttl_us==0u || amr_time_diff(now,s_cmd.validity.stamp)<s_cmd.ttl_us);
}

static void new_session(void)
{
    s_zero_stop=false;
    if (++s_cmd.session == 0u) { s_cmd.session = 1u; }
    s_cmd.rx_seq = 0u;
    s_tracking.last_rx_seq = 0u;
    s_tracking.last_exec_seq = 0u;
    s_tracking.valid = true;
}

void cmd_snapshot_init(void)
{
    /* 上电时调度器尚未启动，此处临界区只是保持一致性，无实际竞争。 */
    amr_critical_enter();

    s_cmd.validity.seq         = 0u;   /* 0 = 从未写入 */
    new_session();
    s_cmd.validity.stamp       = 0u;
    s_cmd.ttl_us               = 0u;
    s_cmd.discard_on_expiry    = false;
    s_cmd.validity.valid_until = 0u;
    s_cmd.chassis.linear       = 0;
    s_cmd.chassis.angular      = 0;
    s_cmd.chassis.mode         = CMD_MODE_STOP;
    s_cmd.chassis.enable       = false;
    s_cmd.rx_seq               = 0u;

    amr_critical_exit();
}

void cmd_snapshot_invalidate(void)
{
    amr_critical_enter();
    new_session();
    s_cmd.validity.seq = 0u;
    s_cmd.validity.valid_until = 0u;
    s_cmd.ttl_us=0u;s_cmd.discard_on_expiry=false;
    s_cmd.chassis.linear = 0;
    s_cmd.chassis.angular = 0;
    s_cmd.chassis.enable = false;
    if (s_cmd.chassis.mode != CMD_MODE_ESTOP) {
        s_cmd.chassis.mode = CMD_MODE_STOP;
    }
    amr_critical_exit();
}

void cmd_snapshot_confirm_local_reset(void)
{
    amr_critical_enter();
    s_cmd.chassis.mode = CMD_MODE_STOP;
    cmd_snapshot_invalidate();
    amr_critical_exit();
}

amr_rc_t cmd_snapshot_write_chassis(const cmd_chassis_t *c, uint32_t seq,
                                   amr_time_us_t now, amr_time_us_t ttl)
{
    if (c == NULL) {
        return AMR_ERR_PARAM;
    }
    if (seq == 0u) {
        /* seq = 0 被保留表示「从未写入」，不能用作真实命令序号。 */
        return AMR_ERR_PARAM;
    }
    if (ttl > AMR_CMD_TTL_MAX_US) {
        return AMR_ERR_RANGE;
    }

    amr_critical_enter();

    /* 安全规则：ESTOP 一旦锁存，应用层不得用一条新命令把它顶掉。
       解除必须走 cmd_snapshot_force_estop() 之外显式的故障复位流程。 */
    if (s_cmd.chassis.mode == CMD_MODE_ESTOP) {
        amr_critical_exit();
        return AMR_ERR_FAULT;
    }

    s_zero_stop=false; /* Legacy writes never acquire local ramp ownership. */
    s_cmd.chassis = *c;
    s_cmd.rx_seq  = seq;
    s_tracking.last_rx_seq = seq;
    s_cmd.validity.stamp       = now;
    s_cmd.ttl_us               = ttl;
    s_cmd.discard_on_expiry    = false;
    s_cmd.validity.valid_until = (ttl == 0u) ? 0u : (amr_time_us_t)(now + ttl);
    if ((ttl != 0u) && (s_cmd.validity.valid_until == 0u)) {
        /* Zero means no expiry. Skip that sentinel when the timer wraps. */
        s_cmd.validity.valid_until = 1u;
    }

    /* seq 从 1 开始递增，回绕时跳过 0，保证「0 = 从未写入」永远成立。 */
    if (s_cmd.validity.seq >= UINT32_MAX) {
        s_cmd.validity.seq = 1u;
    } else {
        s_cmd.validity.seq++;
    }

    amr_critical_exit();
    return AMR_OK;
}
amr_rc_t cmd_snapshot_write_received_chassis(const cmd_chassis_t *c,uint32_t seq,
    amr_time_us_t now,amr_time_us_t ttl)
{
    if(ttl==0){return AMR_ERR_PARAM;}
    amr_critical_enter();
    const bool previous_zero=s_zero_stop;
    const amr_time_us_t previous_at=s_zero_stop_at;
    const amr_rc_t rc=cmd_snapshot_write_chassis(c,seq,now,ttl);
    if(rc==AMR_OK){
        s_cmd.discard_on_expiry=true;
        s_zero_stop=c->mode==CMD_MODE_VELOCITY && c->enable && c->linear==0 && c->angular==0;
        if(s_zero_stop){s_zero_stop_at=previous_zero?previous_at:now;}
    }
    amr_critical_exit();return rc;
}

void cmd_snapshot_force_estop(void)
{
    amr_critical_enter();
    s_zero_stop=false;

    s_cmd.chassis.mode   = CMD_MODE_ESTOP;
    s_cmd.chassis.enable = false;
    s_cmd.chassis.linear  = 0;
    s_cmd.chassis.angular = 0;
    /* 注意：这里**刻意不改** valid_until。
       早先的写法是把它置 0 想表达「立即失效」，但 0 在 amr_validity_ok()
       里表示「永不过期」—— 刚好写反，会让锁存快照继续被判为有效命令。
       现在「不可执行」由 read_valid() 依据 mode 判定，与时间戳无关，
       不会被任何时间值绕过。 */
    if (s_cmd.validity.seq >= UINT32_MAX) {
        s_cmd.validity.seq = 1u;
    } else {
        s_cmd.validity.seq++;
    }

    amr_critical_exit();
}

void cmd_snapshot_read(cmd_snapshot_t *out)
{
    if (out == NULL) {
        return;
    }

    amr_critical_enter();
    *out = s_cmd;
    amr_critical_exit();
}

bool cmd_snapshot_read_valid(cmd_snapshot_t *out, amr_time_us_t now)
{
    cmd_snapshot_t tmp;

    if (out == NULL) {
        return false;
    }

    amr_critical_enter();
    tmp=s_cmd;
    const bool valid=executable(now);
    amr_critical_exit();

    /* ESTOP 是**锁存状态**，不是一条可执行命令：即使时间戳仍然新鲜，
       也绝不能让控制环把它当成有效运动指令读走。 */
    if (tmp.chassis.mode == CMD_MODE_ESTOP) {
        return false;
    }

    if (!valid) {
        if(tmp.discard_on_expiry){
            amr_critical_enter();
            if(s_cmd.session==tmp.session && s_cmd.validity.seq==tmp.validity.seq &&
               s_cmd.chassis.mode!=CMD_MODE_ESTOP){cmd_snapshot_invalidate();}
            amr_critical_exit();
        }
        return false;
    }

    *out = tmp;
    return true;
}

uint32_t cmd_snapshot_last_rx_seq(void)
{
    uint32_t seq;

    amr_critical_enter();
    seq = s_cmd.rx_seq;
    amr_critical_exit();

    return seq;
}

void cmd_snapshot_mark_executed(const cmd_snapshot_t *cmd, amr_time_us_t now)
{
    if (cmd == NULL) { return; }
    amr_critical_enter();
    if ((cmd->session == s_cmd.session) &&
        (cmd->validity.seq == s_cmd.validity.seq) &&
        (cmd->rx_seq == s_cmd.rx_seq) && (cmd->rx_seq != 0u) &&
        (s_cmd.chassis.mode != CMD_MODE_ESTOP) &&
        executable(now)) {
        s_tracking.last_exec_seq = cmd->rx_seq;
    }
    amr_critical_exit();
}

void cmd_snapshot_read_tracking(cmd_tracking_t *out)
{
    if (out == NULL) { return; }
    amr_critical_enter();
    *out = s_tracking;
    amr_critical_exit();
}
