/**
 * @file    test_motion_control.c
 * @brief   L4 运动环单测 —— 端到端：命令快照 → 解算 → RPDO3 帧 → 里程计。
 *
 * 这一层最该被测的不是"能不能发对值"，而是**每一条停止路径**：
 * 现场看到的永远是同一句话"轮子不转"，而原因有七八个。
 * 于是每个用例都先构造出一种"不该动"，再断言**报出来的原因是哪一个**。
 *
 * ⚠️ 这里另有一份精简的假驱动器（与 test_motor_device.c 的那份各自独立）：
 *    本文件只关心"电机是否 READY"这一件事，不需要制造各种 SDO 故障。
 */
#include "amr_test.h"

#include "canopen.h"
#include "can_tx_gate.h"
#include "chassis_control.h"
#include "cmd_snapshot.h"
#include "motion_control.h"
#include "motor_device.h"
#include "safety_supervisor.h"
#include "bms_motion_guard.h"
#include "state_snapshot.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* 精简假驱动器                                                        */
/* ------------------------------------------------------------------ */

typedef struct {
    uint16_t sw;      /**< `0x6041`：由收到的控制字决定 */
    int8_t   mode;    /**< `0x6061` */
    uint32_t acc;     /**< `0x6083` */
    uint32_t dec;     /**< `0x6084` */
} mini_drive_t;

static mini_drive_t s_d[3];        /* 只用 node1 / node2 */

#define RSPQ_MAX  8
static struct { uint32_t id; uint8_t d[8]; } s_q[RSPQ_MAX];
static unsigned s_qn;

static uint32_t le32(const uint8_t *d)
{
    return (uint32_t)d[0] | ((uint32_t)d[1] << 8) |
           ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
}

static void q_push(uint8_t node, uint8_t cmd, uint16_t idx, uint8_t sub, uint32_t v)
{
    if (s_qn >= RSPQ_MAX) {
        return;
    }
    s_q[s_qn].id     = 0x580u + node;
    s_q[s_qn].d[0]   = cmd;
    s_q[s_qn].d[1]   = (uint8_t)(idx & 0xFFu);
    s_q[s_qn].d[2]   = (uint8_t)(idx >> 8);
    s_q[s_qn].d[3]   = sub;
    s_q[s_qn].d[4]   = (uint8_t)(v & 0xFFu);
    s_q[s_qn].d[5]   = (uint8_t)((v >> 8) & 0xFFu);
    s_q[s_qn].d[6]   = (uint8_t)((v >> 16) & 0xFFu);
    s_q[s_qn].d[7]   = (uint8_t)((v >> 24) & 0xFFu);
    s_qn++;
}

static void handle_sdo(uint8_t node, const uint8_t *r)
{
    mini_drive_t *d = &s_d[node];
    const uint16_t idx = (uint16_t)((uint16_t)r[1] | ((uint16_t)r[2] << 8));
    const uint8_t  sub = r[3];

    if (r[0] == 0x40u) {                              /* 读 */
        uint32_t v = 0u;

        switch (idx) {
        case 0x6041u: v = d->sw; break;
        case 0x6061u: v = (uint32_t)(uint8_t)(int8_t)d->mode; break;
        case 0x6083u: v = d->acc; break;
        case 0x6084u: v = d->dec; break;
        default: break;
        }
        q_push(node, 0x43u, idx, sub, v);
        return;
    }

    if ((r[0] & 0xE0u) == 0x20u) {                    /* 写 */
        const uint32_t v = le32(&r[4]);

        switch (idx) {
        case 0x6040u:                                 /* 控制字 → 状态字 */
            if (v == 0x0086u) { d->sw = 0x0040u; }
            else if (v == 0x0006u) { d->sw = 0x4231u; }
            else if (v == 0x0007u) { d->sw = 0x4233u; }
            else if ((v & 0x000Fu) == 0x000Fu) { d->sw = 0x5237u; }
            break;
        case 0x6060u: d->mode = (int8_t)v; break;
        case 0x6083u: d->acc  = v; break;
        case 0x6084u: d->dec  = v; break;
        default: break;
        }
        q_push(node, 0x60u, idx, sub, 0u);
        return;
    }
}

/* RPDO3 记录 */
#define RPDO3_MAX 16
static struct { uint32_t id; int32_t v; } s_pdo[RPDO3_MAX];
static unsigned s_pdon;
static unsigned s_fail_after = 0xFFFFFFFFu;   /**< 发到第 N 帧后开始失败（测"半条命令"）*/

static amr_rc_t fake_send(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    if ((dlc == 4u) && (id >= 0x401u) && (id <= 0x402u)) {
        if (s_pdon >= s_fail_after) {
            return AMR_ERR_BUSY;
        }
        if (s_pdon < RPDO3_MAX) {
            s_pdo[s_pdon].id = id;
            s_pdo[s_pdon].v  = (int32_t)le32(data);
            s_pdon++;
        }
        return AMR_OK;
    }
    if ((dlc == 8u) && (id >= 0x601u) && (id <= 0x602u)) {
        handle_sdo((uint8_t)(id - 0x600u), data);
    }
    return AMR_OK;
}

static unsigned s_pair_budget = 3u, s_pair_free;
static amr_can_tx_gate_t s_pair_gate;
static bool pair_ready(void) { return true; }
static uint32_t pair_slots(void) { return s_pair_free; }
static amr_rc_t pair_submit(const amr_can_frame_t *frame)
{
    const amr_rc_t rc=fake_send(frame->id, frame->data, frame->dlc);
    if (rc == AMR_OK) { --s_pair_free; }
    return rc;
}
static amr_can_tx_result_t fake_pair(const amr_can_frame_t frames[2])
{
    const amr_can_tx_ops_t ops={.ready=pair_ready,.free_slots=pair_slots,.submit=pair_submit};
    s_pair_free=s_pair_budget; /* simulated hardware drains between control periods. */
    return amr_can_tx_submit(frames,2u,&ops,&s_pair_gate);
}
static const amr_canopen_bus_ops_t s_ops = { .send = fake_send, .send_pair = fake_pair };

/* ------------------------------------------------------------------ */
/* 驱动                                                                */
/* ------------------------------------------------------------------ */

static void pump(amr_time_us_t t)
{
    unsigned i;

    for (i = 0u; i < s_qn; i++) {
        amr_can_frame_t f;

        f.id  = s_q[i].id;
        f.dlc = 8u;
        (void)memcpy(f.data, s_q[i].d, 8u);
        amr_canopen_rx(&f, t);
    }
    s_qn = 0u;
}

static void hb(uint8_t node, amr_time_us_t t)
{
    amr_can_frame_t f;

    f.id  = 0x700u + node;
    f.dlc = 1u;
    f.data[0] = 0x05u;
    amr_canopen_rx(&f, t);
}

/** 喂一帧 TPDO2（位置 + 速度），走真实解析路径。 */
static void tpdo2(uint8_t node, int32_t pos, int32_t vel, amr_time_us_t t)
{
    amr_can_frame_t f;
    const uint32_t  p = (uint32_t)pos;
    const uint32_t  v = (uint32_t)vel;

    f.id  = 0x280u + node;
    f.dlc = 8u;
    f.data[0] = (uint8_t)(p & 0xFFu);
    f.data[1] = (uint8_t)((p >> 8) & 0xFFu);
    f.data[2] = (uint8_t)((p >> 16) & 0xFFu);
    f.data[3] = (uint8_t)((p >> 24) & 0xFFu);
    f.data[4] = (uint8_t)(v & 0xFFu);
    f.data[5] = (uint8_t)((v >> 8) & 0xFFu);
    f.data[6] = (uint8_t)((v >> 16) & 0xFFu);
    f.data[7] = (uint8_t)((v >> 24) & 0xFFu);
    amr_canopen_rx(&f, t);
}

static void reset_all(void)
{
    unsigned i;

    for (i = 0u; i < 3u; i++) {
        s_d[i].sw = 0x0040u;
    }
    s_qn = 0u;
    s_pdon = 0u;
    s_fail_after = 0xFFFFFFFFu;
    s_pair_budget = 3u;
    s_pair_gate = (amr_can_tx_gate_t){0};

    amr_canopen_init(&s_ops);
    amr_motor_init();

    cmd_snapshot_init();
    amr_motion_init();
    amr_chassis_init();
}

/** 把两台行走送进 READY（走真实序列）。返回推进后的时刻。 */
static amr_time_us_t to_ready(void)
{
    amr_time_us_t t = 1000u;
    const amr_time_us_t t0 = t;

    hb(1u, t);
    hb(2u, t);
    TEST_EQ(amr_motor_start((1u << AMR_MOTOR_WALK_LEFT) | (1u << AMR_MOTOR_WALK_RIGHT), t), AMR_OK);

    while (amr_time_diff(t, t0) < 3000000u) {
        amr_motor_status_t st;

        amr_canopen_update(t);
        amr_motor_update(t);
        pump(t);
        t += 1000u;

        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        if (st.state == AMR_MOTOR_ST_READY) {
            break;
        }
    }
    return t;
}

static void set_measured_params(bool measured)
{
    amr_chassis_params_t p;

    p.wheel_radius = 100;                    /* 轮半径（直径 200） */
    p.track_width  = measured ? 785 : 0;     /* 实测：两轮外侧面 820 − 轮宽 35 */
    p.gear_num     = 10u;
    p.gear_den     = 1u;
    p.measured     = measured;

    TEST_EQ(amr_chassis_set_params(&p), AMR_OK);
}

/** 让安全表决放行（所有输入都无效）。 */
static void safety_ok(void)
{
    bool in[AMR_SSRC_COUNT];
    unsigned i;

    for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
        in[i] = false;
    }
    (void)amr_safety_init();
    TEST_EQ(amr_safety_update(in), AMR_OK);
    TEST_CHECK(amr_safety_motion_enabled());
}

static void publish_cmd(cmd_mode_t mode, bool enable, amr_time_us_t now,
                        amr_mm_s_t lin, amr_mrad_s_t ang, amr_time_us_t ttl)
{
    cmd_chassis_t c;

    c.linear  = lin;
    c.angular = ang;
    c.mode    = mode;
    c.enable  = enable;

    TEST_EQ(cmd_snapshot_write_chassis(&c, 1u, now, ttl), AMR_OK);
}

/* ================================================================== */

void test_motion_control(void)
{
    amr_motion_status_t ms;
    cmd_tracking_t tracking;

    TEST_BEGIN("BMS loss is telemetry only: chassis continues until normal command expiry");
    {
        state_bms_t bms = {0};
        amr_time_us_t t;
        reset_all(); set_measured_params(true); safety_ok();
        t = to_ready();
        state_snapshot_init(); amr_bms_motion_guard_init(true);
        bms.online = true; bms.have_monitor = true;
        bms.monitor_stamp = t; bms.sample_ttl = 3000000u;
        state_snapshot_set_bms(&bms);
        amr_bms_motion_guard_update(t);
        publish_cmd(CMD_MODE_VELOCITY,true,t,200,0,200000u);
        amr_motion_update(t);
        amr_motion_read_status(&ms);
        TEST_CHECK(ms.active);
        bms.online = false; state_snapshot_set_bms(&bms);
        amr_bms_motion_guard_update(t + 1000u);
        s_pdon = 0u;
        amr_motion_update(t + 5000u);
        TEST_EQ(s_pdon,2u);TEST_CHECK(s_pdo[0].v!=0 && s_pdo[1].v!=0);
        amr_motion_read_status(&ms);
        TEST_CHECK(ms.active);
        TEST_EQ(amr_safety_faults(),FAULT_BIT_NONE);
        safety_ok(); amr_bms_motion_guard_init(false);
    }

    /* ---------- 无命令 ---------- */
    TEST_BEGIN("没有有效命令：报 NOCMD，并给已 READY 的电机主动发 0");
    reset_all();
    {
        amr_time_us_t t;

        set_measured_params(true);
        safety_ok();
        t = to_ready();

        s_pdon = 0u;
        amr_motion_update(t);
        amr_motion_read_status(&ms);
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_NO_CMD);
        TEST_CHECK(!ms.active);
        /* ⚠️ 关键：停止不是"不发了"，而是**主动发 0**。
           2026-10-09 起每拍**轮转发一台**（邮箱争用：连发 4 帧溢出），
           两台各每 200 ms 一次 —— 这里第一拍只发 1 台。 */
        TEST_EQ(s_pdon, 1);
        TEST_EQ(s_pdo[0].v, 0);
        {
            const uint32_t first_id = s_pdo[0].id;
            /* 再拍一次（越过 100 ms 重发间隔）应轮转到另一台 ⇒ 两台都归零 */
            s_pdon = 0u;
            amr_motion_update(t + 100000u);
            TEST_EQ(s_pdon, 1);
            TEST_EQ(s_pdo[0].v, 0);
            TEST_CHECK(s_pdo[0].id != first_id);
        }
    }

    /* ---------- 正常运动 ---------- */
    TEST_BEGIN("正常命令：RUN，两台 RPDO3 是镜像后的值（直行时异号）");
    {
        amr_time_us_t t;

        reset_all();
        set_measured_params(true);
        safety_ok();
        t = to_ready();

        publish_cmd(CMD_MODE_VELOCITY, true, t, 200, 0, 200000u);
        s_pdon = 0u;
        amr_motion_update(t);

        amr_motion_read_status(&ms);
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_NONE);
        TEST_CHECK(ms.active);
        TEST_EQ(ms.cmds, 1);
        TEST_EQ(s_pdon, 2);
        TEST_EQ(s_pdo[0].id, 0x401);
        TEST_EQ(s_pdo[1].id, 0x402);
        /* 直行 ⇒ 左负右正（镜像在下层完成，本层原样发） */
        TEST_CHECK(s_pdo[0].v < 0);
        TEST_CHECK(s_pdo[1].v > 0);
        TEST_EQ(s_pdo[0].v, -s_pdo[1].v);
        cmd_snapshot_read_tracking(&tracking);
        TEST_CHECK(tracking.valid);
        TEST_EQ(tracking.last_rx_seq, 1u);
        TEST_EQ(tracking.last_exec_seq, 1u);
    }

    /* ---------- 命令平滑已接入（L3 cmd_arbiter） ---------- */
    TEST_BEGIN("平滑已接入：第一拍远小于目标，1.6 s 后精确收敛到无平滑值");
    {
        cmd_chassis_t c;
        int32_t       ref[AMR_CHASSIS_WHEELS];
        amr_time_us_t t;
        int32_t       first;
        int32_t       full;
        unsigned      i;

        reset_all();
        set_measured_params(true);
        safety_ok();
        t = to_ready();

        /* ⚠️ TTL 只能取上限（1 s）—— 再长会被下发环节拒掉，命令根本进不来。
           而 800 mm/s 的爬升要 1.6 s ⇒ **必须像真实系统那样周期重发**。 */
        publish_cmd(CMD_MODE_VELOCITY, true, t, 800, 0, AMR_CMD_TTL_MAX_US);
        amr_motion_update(t);
        amr_motion_read_status(&ms);

        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_NONE);
        TEST_CHECK(ms.active);

        first = ms.drive[AMR_CHASSIS_LEFT];      /* 镜像后：直行时左轮为负 */
        TEST_CHECK(first < 0);

        /* 无平滑时应有的值 —— **问解算层要**，不写死魔数（换参数它自动跟着变） */
        c.linear  = 800;
        c.angular = 0;
        c.mode    = CMD_MODE_VELOCITY;
        c.enable  = true;
        TEST_EQ(amr_chassis_twist_to_drive(&c, ref), AMR_OK);
        full = ref[AMR_CHASSIS_LEFT];

        /* ① 接线证据：第一拍必须远小于目标。少了这一条，
              "平滑接错位置（比如接在解算之后）"在本用例里看不出来。 */
        TEST_CHECK(-first < -full / 10);

        /* ② 收敛：330 拍 = 1.65 s > 800 / 500 = 1.6 s ⇒ 精确追平 */
        for (i = 0u; i < 330u; i++) {
            t += 5000u;
            if ((i % 20u) == 0u) {
                publish_cmd(CMD_MODE_VELOCITY, true, t, 800, 0,
                            AMR_CMD_TTL_MAX_US);
            }
            amr_motion_update(t);
        }
        amr_motion_read_status(&ms);
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_NONE);
        TEST_EQ(ms.drive[AMR_CHASSIS_LEFT], full);
        TEST_EQ(ms.drive[AMR_CHASSIS_LEFT], -ms.drive[AMR_CHASSIS_RIGHT]);
    }

    /* ---------- 命令过期 ---------- */
    TEST_BEGIN("命令过期：判 NO_CMD（不是继续按旧速度跑）");
    {
        amr_time_us_t t;

        reset_all();
        set_measured_params(true);
        safety_ok();
        t = to_ready();

        publish_cmd(CMD_MODE_VELOCITY, true, t, 200, 0, 100000u);   /* 100 ms 有效期 */
        amr_motion_update(t);
        amr_motion_update(t + 200000u);                             /* 过期了 */

        amr_motion_read_status(&ms);
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_NO_CMD);
    }

    /* ---------- 安全不放行 ---------- */
    TEST_BEGIN("安全未放行：判 SAFETY（急停/防撞锁存后必须立刻归零）");
    {
        amr_time_us_t t;
        bool in[AMR_SSRC_COUNT];
        unsigned i;

        reset_all();
        set_measured_params(true);
        safety_ok();
        t = to_ready();

        publish_cmd(CMD_MODE_VELOCITY, true, t, 200, 0, 500000u);
        amr_motion_update(t);
        amr_motion_read_status(&ms);
        TEST_CHECK(ms.active);

        /* 按下急停 */
        for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
            in[i] = false;
        }
        in[AMR_SSRC_ESTOP] = true;
        (void)amr_safety_update(in);

        s_pdon = 0u;
        amr_motion_update(t + 5000u);
        amr_motion_read_status(&ms);
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_SAFETY);
        TEST_CHECK(!ms.active);
        TEST_EQ(s_pdon, 1);          /* 立刻归零（轮转：每拍一台） */
        TEST_EQ(s_pdo[0].v, 0);
    }

    /* ---------- 命令自身的两条判据 ---------- */
    TEST_BEGIN("命令未使能 / 模式不对：分别判 DISABLED 与 MODE");
    {
        amr_time_us_t t;

        reset_all();
        set_measured_params(true);
        safety_ok();
        t = to_ready();

        publish_cmd(CMD_MODE_VELOCITY, false, t, 200, 0, 500000u);
        amr_motion_update(t);
        amr_motion_read_status(&ms);
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_DISABLED);

        publish_cmd(CMD_MODE_STOP, true, t, 200, 0, 500000u);
        amr_motion_update(t);
        amr_motion_read_status(&ms);
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_MODE);
    }

    /* ---------- 参数未实测 ---------- */
    TEST_BEGIN("机械参数未实测：判 PARAM，**不拿 TBD 换算**（那是看着像数的错）");
    {
        amr_time_us_t t;

        reset_all();
        set_measured_params(false);      /* measured = false */
        safety_ok();
        t = to_ready();

        publish_cmd(CMD_MODE_VELOCITY, true, t, 200, 0, 500000u);
        s_pdon = 0u;
        amr_motion_update(t);
        amr_motion_read_status(&ms);
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_PARAM);
        TEST_CHECK(!ms.active);
        TEST_EQ(s_pdon, 1);              /* 归零仍然要发（轮转：每拍一台） */
        TEST_EQ(s_pdo[0].v, 0);
    }

    /* ---------- 电机未就绪 ---------- */
    TEST_BEGIN("电机未使能：判 MOTOR（而不是'发了但没动'）");
    {
        amr_time_us_t t = 2000u;

        reset_all();
        set_measured_params(true);
        safety_ok();
        /* 故意不启动电机序列 */

        publish_cmd(CMD_MODE_VELOCITY, true, t, 200, 0, 500000u);
        amr_motion_update(t);
        amr_motion_read_status(&ms);
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_NOT_READY);
    }

    /* ---------- 半条命令（BUSY） ---------- */
    TEST_BEGIN("半条命令（第二台 BUSY）：状态保持不动，下拍重发补上");
    {
        amr_time_us_t t;

        reset_all();
        set_measured_params(true);
        safety_ok();
        t = to_ready();

        publish_cmd(CMD_MODE_VELOCITY, true, t, 200, 0, 500000u);
        s_pdon = 0u;
        s_fail_after = 1u;               /* 第 0 帧能发，第 1 帧起 BUSY */
        amr_motion_update(t);

        amr_motion_read_status(&ms);
        /* ⚠️ 2026-10-09：BUSY（邮箱满）是"暂时的"，不是"故障"。
           把它当故障 ⇒ 偶发丢帧变成"速度 ↔ 0"交替 ⇒ 机械顿挫。
           ⇒ 本拍未完成双侧提交、下拍重发，状态保持：不报 STOP_BUSY、不置 active。
           第一侧可能已经交付，不能把此路径当成两侧原子提交。 */
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_NONE);
        TEST_CHECK(!ms.active);
        TEST_EQ(ms.cmds, 0);
        cmd_snapshot_read_tracking(&tracking);
        TEST_EQ(tracking.last_rx_seq, 1u);
        TEST_EQ(tracking.last_exec_seq, 0u);
        TEST_EQ(s_pdon, 1u);

        /* 下拍邮箱恢复，两台都发新值 ⇒ 上一拍的"半条命令"被补上。 */
        s_fail_after = 0xFFFFFFFFu;      /* 恢复发送 */
        s_pdon = 0u;
        amr_motion_update(t + 5000u);
        amr_motion_read_status(&ms);
        TEST_EQ((int)ms.reason, (int)AMR_MOTION_STOP_NONE);
        TEST_CHECK(ms.active);
        TEST_EQ(ms.cmds, 1);
        TEST_EQ(s_pdon, 2);              /* 两台都发 */
        TEST_CHECK(s_pdo[0].v < 0);      /* 直行 ⇒ 左负右正 */
        TEST_CHECK(s_pdo[1].v > 0);
        cmd_snapshot_read_tracking(&tracking);
        TEST_EQ(tracking.last_exec_seq, 1u);

        /* 已运行后下一条命令半侧BUSY：active会保留，但不能推进执行序号。 */
        {
            const cmd_chassis_t c = {200, 0, CMD_MODE_VELOCITY, true};
            TEST_EQ(cmd_snapshot_write_chassis(&c, 2u, t + 10000u, 200000u), AMR_OK);
            s_pdon = 0u;
            s_fail_after = 1u;
            amr_motion_update(t + 10000u);
            amr_motion_read_status(&ms);
            TEST_CHECK(ms.active);
            TEST_EQ(ms.cmds, 1u);
            TEST_EQ(s_pdon, 1u);
            cmd_snapshot_read_tracking(&tracking);
            TEST_EQ(tracking.last_rx_seq, 2u);
            TEST_EQ(tracking.last_exec_seq, 1u);

            s_pdon = 0u;
            s_fail_after = 0xFFFFFFFFu;
            amr_motion_update(t + 15000u);
            amr_motion_read_status(&ms);
            TEST_EQ(s_pdon, 2u);
            TEST_EQ(ms.cmds, 2u);
            cmd_snapshot_read_tracking(&tracking);
            TEST_EQ(tracking.last_exec_seq, 2u);
        }
    }

    TEST_BEGIN("Live pair adapter: one/two available slots reject a nonzero pair, then recover");
    {
        reset_all();set_measured_params(true);safety_ok();
        const amr_time_us_t t=to_ready();
        publish_cmd(CMD_MODE_VELOCITY,true,t,200,0,200000u);
        s_pdon=0u;s_pair_budget=1u;
        amr_motion_update(t);
        TEST_EQ(s_pdon,0u);
        cmd_snapshot_read_tracking(&tracking);TEST_EQ(tracking.last_exec_seq,0u);
        s_pair_budget=2u;amr_motion_update(t+5000u);
        TEST_EQ(s_pdon,0u);
        cmd_snapshot_read_tracking(&tracking);TEST_EQ(tracking.last_exec_seq,0u);
        s_pair_budget=3u;amr_motion_update(t+10000u);
        TEST_EQ(s_pdon,2u);
        cmd_snapshot_read_tracking(&tracking);TEST_EQ(tracking.last_exec_seq,1u);
    }

    /* ---------- 里程计 ---------- */
    TEST_BEGIN("里程计：走真实 TPDO2 → 位置反馈路径，距离与转角都要对");
    {
        amr_time_us_t t;

        reset_all();
        set_measured_params(true);
        safety_ok();
        t = to_ready();

        /* 先下一条命令 —— 里程计只在"发过运动指令之后"才工作（见 motion_control.c）。
           ⚠️ TTL 必须 ≤ `AMR_CMD_TTL_MAX_US`（1 s），否则下发会被拒、`cmds` 一直是 0。
           里程计只依赖"发过命令"这个事实，不依赖命令是否还在有效期内，
           所以短 TTL 完全够用。 */
        publish_cmd(CMD_MODE_VELOCITY, true, t, 200, 0, AMR_CMD_TTL_MAX_US);
        amr_motion_update(t);

        /* ⚠️ 回归：**第一帧就是大绝对位置时不能起跳**。
           台架上正是这样：车一动没动，`od=3188`（约 33 m）。
           根因是驱动器报**绝对位置**（实测 n1 = 3473852 inc ≈ 53 转），
           而 `position_inc` 在收到第一帧之前是 0 —— 那个差值不是位移。 */
        amr_chassis_odom_reset();
        tpdo2(1u, 3473852, 0, t);
        tpdo2(2u, 6652066, 0, t);
        amr_motion_update_odom(t);
        amr_motion_read_status(&ms);
        TEST_EQ(ms.odom_distance, 0);      /* ⇐ 绝不能是 33 m */
        TEST_EQ(ms.odom_theta, 0);

        /* 先喂一帧建立基准 */
        amr_chassis_odom_reset();
        tpdo2(1u, 0, 0, t);
        tpdo2(2u, 0, 0, t);
        amr_motion_update_odom(t);

        /* 直行：两侧各前进 655360 inc（电机 10 转 = 轮 1 转）——
           ⚠️ 左轮前进对应**负**的驱动器读数（镜像），右轮正 */
        t += 1000u;
        tpdo2(1u, -655360, 0, t);
        tpdo2(2u,  655360, 0, t);
        amr_motion_update_odom(t);

        amr_motion_read_status(&ms);
        TEST_EQ(ms.odom_distance, 628);          /* 2π × 100 = 628.3 mm */
        TEST_CHECK(ms.odom_turn_ready);          /* 轮距 785 已实测 ⇒ 转角有效 */
        TEST_EQ(ms.odom_theta, 0);

        /* 原地转：左轮停、右轮后退一转
           ⚠️ **必须重新建基准**：若接着上一组喂，右轮是从 `+655360`（前进）走到
              `−655360`（后退），那是**两转**不是一转，转角会翻倍。
              这与 test_chassis_control.c 里栽的是同一个坑 —— 现场表现是
              "转角差一倍"，而实现完全正确。 */
        amr_chassis_odom_reset();
        tpdo2(1u, 0, 0, t);
        tpdo2(2u, 0, 0, t);
        amr_motion_update_odom(t);
        t += 1000u;
        tpdo2(1u, 0, 0, t);                      /* 左轮不动 */
        tpdo2(2u, -655360, 0, t);                /* 右轮后退一转 */
        amr_motion_update_odom(t);

        amr_motion_read_status(&ms);
        TEST_EQ(ms.odom_distance, -314);         /* (0 + (−628.3)) / 2 */
        TEST_EQ(ms.odom_theta, -800);            /* −628.3 / 0.785 ⇒ 钉住轮距 785 */
    }

    /* ---------- 未就绪的反馈 ---------- */
    TEST_BEGIN("电机未就绪时的反馈不进里程计（使能过程产生的反馈不算位移）");
    reset_all();
    set_measured_params(true);
    safety_ok();
    {
        amr_time_us_t t = 2000u;

        /* 故意**不启动**电机序列 ⇒ 两台都不是 READY。
           台架上正是这段窗口在污染里程计：使能过程本身会产生反馈，
           而其中的位置不是"我们让它走出来的"。 */
        tpdo2(1u, 3473852, 0, t);
        tpdo2(2u, 6652066, 0, t);
        amr_motion_update_odom(t);
        t += 1000u;
        tpdo2(1u, 3600000, 0, t);      /* 又"走"了 12.6 万 inc */
        tpdo2(2u, 6800000, 0, t);
        amr_motion_update_odom(t);

        amr_motion_read_status(&ms);
        TEST_EQ(ms.odom_distance, 0);  /* ⇐ 两台都没就绪 ⇒ 一律不算位移 */
        TEST_EQ(ms.odom_theta, 0);
    }

    TEST_BEGIN("电机已就绪但**没下过命令** ⇒ 反馈照样不进里程计");
    reset_all();
    set_measured_params(true);
    safety_ok();
    {
        amr_time_us_t t = to_ready();

        /* 使能过程的反馈就是这个样子：位置突然出现、数值很大 */
        tpdo2(1u, 0, 0, t);            /* 使能期那帧"位置 0" */
        tpdo2(2u, 0, 0, t);
        amr_motion_update_odom(t);

        t += 1000u;
        tpdo2(1u, 3473852, 0, t);      /* 紧接着的真实绝对位置 */
        tpdo2(2u, 6652066, 0, t);
        amr_motion_update_odom(t);

        amr_motion_read_status(&ms);
        TEST_EQ(ms.odom_distance, 0);  /* ⇐ 没下过命令 ⇒ 不可能有位移 */
        TEST_EQ(ms.odom_theta, 0);

        /* 一旦下过命令，里程计才开始工作，且**以命令后的第一对反馈为基准** */
        publish_cmd(CMD_MODE_VELOCITY, true, t, 200, 0, AMR_CMD_TTL_MAX_US);
        amr_motion_update(t);
        t += 1000u;
        tpdo2(1u, -655360, 0, t);      /* 左轮前进：读数取负 */
        tpdo2(2u,  655360, 0, t);
        amr_motion_update_odom(t);
        t += 1000u;
        tpdo2(1u, -1310720, 0, t);     /* 再走一轮转 */
        tpdo2(2u,  1310720, 0, t);
        amr_motion_update_odom(t);

        amr_motion_read_status(&ms);
        TEST_EQ(ms.odom_distance, 628);   /* 基准取自命令之后 ⇒ 只算真实位移 */
        TEST_EQ(ms.odom_theta, 0);
    }

    /* ---------- 停止原因短名 ---------- */
    TEST_BEGIN("停止原因短名：诊断行可读，未知值不崩");
    TEST_CHECK(strcmp(amr_motion_stop_name(AMR_MOTION_STOP_NONE), "RUN") == 0);
    TEST_CHECK(strcmp(amr_motion_stop_name(AMR_MOTION_STOP_SAFETY), "SAFETY") == 0);
    TEST_CHECK(strcmp(amr_motion_stop_name((amr_motion_stop_t)99), "?") == 0);
    amr_motion_read_status(NULL);      /* 不崩 */
    TEST_CHECK(1);
}
