/**
 * @file    test_motor_device.c
 * @brief   L2 电机设备层单测 —— 用**真实的 CANopen 层** + 假总线 + 假驱动器。
 *
 * 为什么用真 CANopen 而不是把 SDO 也打桩：
 *   本层最容易错的地方恰好在两层之间 —— "SDO 回来了没有"、"槽被占时该不该推进"、
 *   "超时算谁的责任"。把下层打桩就等于把这些假设自己写一遍再自己验证一遍，
 *   现场永远不会按那套假设走。这里让真实的帧层参与，只在**最外面**换掉收发。
 *
 * 假驱动器按 §6.3 的实测行为写：控制字分级迁移、`0x6061` 是实际模式、
 * `0x6083` 可以被写成 0（那正是"电机不动"的现场根因）。每个"坏行为"都能单独开关，
 * 于是每一条故障路径都可以被**主动制造**出来，而不是等它在台架上偶发。
 */
#include "amr_test.h"
#include "canopen.h"
#include "motor_device.h"
#include "../../config/motor_stop_config.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* 假驱动器                                                            */
/* ------------------------------------------------------------------ */

#define FD_NODES   4u

typedef struct {
    bool     respond;      /**< false ⇒ 收到 SDO 请求但不回（制造超时） */
    bool     mode_stuck;   /**< `0x6060` 写不进去（实际模式仍不是 3）     */
    bool     acc_stuck;    /**< `0x6083/0x6084` 写不进去（实测原值 0）    */
    bool     stuck_ready;  /**< 使能后停在 Switched on，进不了 OP_EN      */
    uint16_t sw;           /**< `0x6041` */
    int8_t   mode;         /**< `0x6061` */
    uint32_t acc;          /**< `0x6083` */
    uint32_t dec;          /**< `0x6084` */
    uint16_t cw_last;      /**< 最后一次 `0x6040`（用来验证我们写的是 0x1F） */
    int32_t target,velocity;
    bool ignore_release;
    unsigned release_writes,enable_writes;
} fake_drive_t;

static fake_drive_t s_fd[FD_NODES + 1u];

/* 待回灌的响应队列（**不能**在 fake_send 里同步回灌：
   canopen 是"先发、后置 BUSY"，同步回灌会被当成无作业的迟到响应而丢弃） */
#define RSPQ_MAX  8
typedef struct { uint32_t id; uint8_t dlc; uint8_t data[8]; } rsp_t;
static rsp_t    s_rspq[RSPQ_MAX];
static unsigned s_rspq_n;

/* 记下所有发出去的 RPDO3，用于验证目标值与"停车发 0" */
#define RPDO3_MAX  32
typedef struct { uint32_t id; int32_t value; } rpdo3_t;
static rpdo3_t  s_rpdo3[RPDO3_MAX];
static unsigned s_rpdo3_n;

/* ------------------------------------------------------------------ */
/* 小工具                                                              */
/* ------------------------------------------------------------------ */

static uint32_t le32(const uint8_t *d)
{
    return (uint32_t)d[0] | ((uint32_t)d[1] << 8) |
           ((uint32_t)d[2] << 16) | ((uint32_t)d[3] << 24);
}

static void push_rsp(uint8_t node, const uint8_t *d)
{
    if (s_rspq_n >= RSPQ_MAX) {
        return;
    }
    s_rspq[s_rspq_n].id  = 0x580u + node;
    s_rspq[s_rspq_n].dlc = 8u;
    (void)memcpy(s_rspq[s_rspq_n].data, d, 8u);
    s_rspq_n++;
}

static void apply_cw(fake_drive_t *d, uint16_t cw)
{
    d->cw_last = cw;

    if (cw == 0x0086u) {                 /* 错误复位 ⇒ Switch on disabled */
        d->sw = 0x0040u;
        return;
    }
    if (cw == 0x0006u) {                 /* Shutdown ⇒ Ready to switch on */
        d->sw = 0x4231u;
        return;
    }
    if (cw == 0x0007u) {                 /* Switch on ⇒ Switched on */
        d->sw = 0x4233u;
        return;
    }
    if ((cw & 0x000Fu) == 0x000Fu) {     /* Enable operation ⇒ Operation enabled */
        d->sw = d->stuck_ready ? 0x4233u : 0x5237u;
    }
}

static void handle_sdo(uint8_t node, fake_drive_t *d, const uint8_t *req)
{
    const uint8_t  cmd = req[0];
    const uint16_t idx = (uint16_t)((uint16_t)req[1] | ((uint16_t)req[2] << 8));
    const uint8_t  sub = req[3];
    uint8_t        rsp[8];
    uint32_t       v;

    (void)memset(rsp, 0, sizeof(rsp));

    if (cmd == 0x40u) {                          /* ---- 读请求 ---- */
        switch (idx) {
        case 0x6041u: v = d->sw; break;
        case 0x6061u: v = (uint32_t)(uint8_t)(int8_t)d->mode; break;
        case 0x60ffu: v = (uint32_t)d->target; break;
        case 0x606cu: v = (uint32_t)d->velocity; break;
        case 0x6083u: v = d->acc; break;
        case 0x6084u: v = d->dec; break;
        default:                                     /* 未支持对象 ⇒ 中止 */
            rsp[0] = 0x80u;
            rsp[1] = req[1]; rsp[2] = req[2]; rsp[3] = sub;
            rsp[4] = 0x02u; rsp[5] = 0x00u; rsp[6] = 0x01u; rsp[7] = 0x06u;
            push_rsp(node, rsp);
            return;
        }
        rsp[0] = 0x43u;                              /* 加速上传、4 字节 */
        rsp[1] = req[1]; rsp[2] = req[2]; rsp[3] = sub;
        rsp[4] = (uint8_t)(v & 0xFFu);
        rsp[5] = (uint8_t)((v >> 8) & 0xFFu);
        rsp[6] = (uint8_t)((v >> 16) & 0xFFu);
        rsp[7] = (uint8_t)((v >> 24) & 0xFFu);
        push_rsp(node, rsp);
        return;
    }

    if ((cmd & 0xE0u) == 0x20u) {                /* ---- 写请求 ---- */
        v = le32(&req[4]);
        switch (idx) {
        case 0x6040u:
            if(v==6u){++d->release_writes;if(d->ignore_release){break;}}
            if((v&15u)==15u){++d->enable_writes;}
            apply_cw(d, (uint16_t)v); break;
        case 0x6060u: if (!d->mode_stuck) { d->mode = (int8_t)v; } break;
        case 0x6083u: if (!d->acc_stuck)  { d->acc  = v; } break;
        case 0x6084u: if (!d->acc_stuck)  { d->dec  = v; } break;
        default: break;
        }
        rsp[0] = 0x60u;                              /* 写确认 */
        rsp[1] = req[1]; rsp[2] = req[2]; rsp[3] = sub;
        push_rsp(node, rsp);
        return;
    }
}

static amr_rc_t fake_send(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    if ((dlc == 4u) && (id >= 0x401u) && (id <= 0x404u)) {          /* RPDO3 */
        s_fd[id-0x400u].target=(int32_t)le32(data);
        if (s_rpdo3_n < RPDO3_MAX) {
            s_rpdo3[s_rpdo3_n].id    = id;
            s_rpdo3[s_rpdo3_n].value = (int32_t)le32(data);
            s_rpdo3_n++;
        }
        return AMR_OK;
    }

    if ((dlc == 8u) && (id >= 0x601u) && (id <= 0x604u)) {          /* SDO 请求 */
        const uint8_t node = (uint8_t)(id - 0x600u);

        if (s_fd[node].respond) {
            handle_sdo(node, &s_fd[node], data);
        }
        return AMR_OK;
    }
    return AMR_OK;
}

static const amr_canopen_bus_ops_t s_ops = { .send = fake_send };

/* ------------------------------------------------------------------ */
/* 时序驱动                                                            */
/* ------------------------------------------------------------------ */

static void pump(amr_time_us_t t)
{
    unsigned i;

    for (i = 0u; i < s_rspq_n; i++) {
        amr_can_frame_t f;

        f.id  = s_rspq[i].id;
        f.dlc = s_rspq[i].dlc;
        (void)memcpy(f.data, s_rspq[i].data, 8u);
        amr_canopen_rx(&f, t);
    }
    s_rspq_n = 0u;
}

static void feed_hb(uint8_t node, amr_time_us_t t)
{
    amr_can_frame_t f;

    f.id  = 0x700u + node;
    f.dlc = 1u;
    f.data[0] = 0x05u;
    amr_canopen_rx(&f, t);
}

/**
 * @brief 推进 1 ms：设备层 → 帧层 → 回灌响应。
 *
 * ⚠️ **`amr_canopen_update()` 不能省** —— SDO 的超时与重试全在它里面推进。
 *    漏掉它，SDO 作业会永远停在 BUSY，序列一步都不走，
 *    而现场表现与"驱动器不理人"完全一样。（这正是本用例第一次跑出来的样子。）
 *    真实系统里它由 CANopen 任务按 1 ms 节拍调用。
 */
static void tick(amr_time_us_t t)
{
    amr_motor_update(t);
    amr_canopen_update(t);
    pump(t);
}

/** 从 *t 起推进最多 limit_us，直到角色达到 want 状态。 */
static bool run_until(amr_motor_role_t role, amr_motor_state_t want,
                      amr_time_us_t *t, amr_time_us_t limit_us)
{
    const amr_time_us_t t0 = *t;

    while (amr_time_diff(*t, t0) < limit_us) {
        amr_motor_status_t st;

        tick(*t);
        *t += 1000u;

        amr_motor_read_status(role, &st);
        if (st.state == want) {
            return true;
        }
    }
    return false;
}

static void advance(amr_time_us_t *t, amr_time_us_t us)
{
    const amr_time_us_t t0 = *t;

    while (amr_time_diff(*t, t0) < us) {
        tick(*t);
        *t += 1000u;
    }
}

/** 推进期间按 500 ms 给指定节点喂心跳 —— 让**另一个**节点自然超窗。 */
static void advance_hb(amr_time_us_t *t, amr_time_us_t us, uint8_t node)
{
    const amr_time_us_t t0  = *t;
    amr_time_us_t       hb  = *t;

    while (amr_time_diff(*t, t0) < us) {
        if (amr_time_diff(*t, hb) >= 500000u) {
            feed_hb(node, *t);
            hb = *t;
        }
        tick(*t);
        *t += 1000u;
    }
}

/* ------------------------------------------------------------------ */
/* 场景准备                                                            */
/* ------------------------------------------------------------------ */

static void reset_all(void)
{
    unsigned i;

    (void)memset(s_fd, 0, sizeof(s_fd));
    for (i = 1u; i <= FD_NODES; i++) {
        s_fd[i].respond = true;
        s_fd[i].sw      = 0x0040u;      /* 上电：Switch on disabled */
    }
    s_rspq_n  = 0u;
    s_rpdo3_n = 0u;

    amr_canopen_init(&s_ops);
    amr_motor_init();
}

/** 心跳先到，再启动两台行走 —— 与真实现场顺序一致。 */
static amr_time_us_t start_walk_pair(void)
{
    amr_time_us_t t = 1000u;

    feed_hb(1u, t);
    feed_hb(2u, t);
    TEST_EQ(amr_motor_start((1u << AMR_MOTOR_WALK_LEFT) | (1u << AMR_MOTOR_WALK_RIGHT), t), AMR_OK);
    return t;
}

/* ================================================================== */
/* 用例                                                                */
/* ================================================================== */

void test_motor_device(void)
{
    /* ---------- 角色 ↔ 节点 ---------- */
    TEST_BEGIN("角色映射：左=node1、右=node2（实测定的，不是按号猜）");
    TEST_EQ(amr_motor_node_of(AMR_MOTOR_WALK_LEFT), 1);
    TEST_EQ(amr_motor_node_of(AMR_MOTOR_WALK_RIGHT), 2);
    TEST_EQ(amr_motor_node_of(AMR_MOTOR_LIFT), 3);
    TEST_EQ(amr_motor_node_of(AMR_MOTOR_ROTATE), 4);
    {
        amr_motor_role_t r = AMR_MOTOR_ROLE_COUNT;

        TEST_CHECK(amr_motor_role_of_node(2u, &r));
        TEST_EQ((int)r, (int)AMR_MOTOR_WALK_RIGHT);
        TEST_CHECK(!amr_motor_role_of_node(9u, &r));
    }

    /* ---------- 正常序列 ---------- */
    TEST_BEGIN("正常序列：跑完进 READY，且控制字、加速度、模式都真的写下去了");
    reset_all();
    {
        amr_time_us_t  t = start_walk_pair();
        amr_motor_status_t st;

        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_READY, &t, 3000000u));
        /* 右轮同批启动，应当也到了同样状态 */
        amr_motor_read_status(AMR_MOTOR_WALK_RIGHT, &st);
        TEST_EQ((int)st.state, (int)AMR_MOTOR_ST_READY);

        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        TEST_EQ((int)st.state, (int)AMR_MOTOR_ST_READY);
        TEST_EQ(st.status_word, 0x5237);      /* Operation enabled */
        TEST_EQ(st.mode_actual, 3);           /* 实际模式确实是速度模式 */
        TEST_EQ(st.verify_fail, 0);
        TEST_EQ(st.sdo_fail, 0);
        TEST_CHECK(st.online);

        /* 驱动器侧：加速度/减速度被写到 107374，而不是留下实测的 0 / 1 */
        TEST_EQ(s_fd[1].acc, 107374);
        TEST_EQ(s_fd[1].dec, 107374);
        /* 控制字最后一步是含 bit4 的 0x1F（见 motor_device.c 顶部的开放问题） */
        TEST_EQ(s_fd[1].cw_last, 0x001F);
        /* 一台驱动器都没收到过 RPDO3 —— 使能阶段不该产生运动指令 */
        TEST_EQ(s_rpdo3_n, 0);
    }

    /* ---------- 目标值下发 ---------- */
    TEST_BEGIN("目标值：经 RPDO3、**符号原样**（镜像只在 chassis_control 一处）");
    reset_all();
    {
        amr_time_us_t t = start_walk_pair();

        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_READY, &t, 3000000u));
        s_rpdo3_n = 0u;      /* 使能阶段不该产生运动指令；清干净再看 */

        TEST_EQ(amr_motor_set_target(AMR_MOTOR_WALK_LEFT, -52429), AMR_OK);
        TEST_EQ(amr_motor_set_target(AMR_MOTOR_WALK_RIGHT, 52429), AMR_OK);
        TEST_EQ(s_rpdo3_n, 2);
        TEST_EQ(s_rpdo3[0].id, 0x401);
        TEST_EQ(s_rpdo3[0].value, -52429);    /* 左轮前进 = 负，这里**不取反** */
        TEST_EQ(s_rpdo3[1].id, 0x402);
        TEST_EQ(s_rpdo3[1].value, 52429);

        /* 停车：显式发 0（不发送 ≠ 停止） */
        TEST_EQ(amr_motor_all_stop(), 2);
        TEST_EQ(s_rpdo3_n, 4);
        TEST_EQ(s_rpdo3[2].value, 0);
        TEST_EQ(s_rpdo3[3].value, 0);
    }

    /* ---------- 未 READY 时拒绝 ---------- */
    TEST_BEGIN("未 READY 就发目标值：报 NOT_READY，不假装已下达");
    reset_all();
    {
        amr_time_us_t t = start_walk_pair();

        TEST_EQ(amr_motor_set_target(AMR_MOTOR_WALK_LEFT, 52429), AMR_ERR_NOT_READY);
        tick(t);

        /* 机构角色已放开（`AMR_MOTOR_ALLOW_MECH_ROLES = 1`）⇒ 不再是"角色非法"，
           而是"**没启动**"：明确区分"这条路本版不通"和"还没到那一步"。 */
        TEST_EQ(amr_motor_set_target(AMR_MOTOR_ROTATE, 1), AMR_ERR_NOT_READY);
        /* stop 是兜底动作，不要求 READY —— 任何时候都该发得出去 */
        TEST_EQ(amr_motor_all_stop(), 2);
    }

    /* ---------- 实际模式不是 3 ⇒ 致命 ---------- */
    TEST_BEGIN("0x6061 实际模式不是 3：直接判故障（模式不对，设定值的含义就是错的）");
    reset_all();
    s_fd[1].mode_stuck = true;
    {
        amr_time_us_t  t = start_walk_pair();
        amr_motor_status_t st;

        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_FAULT, &t, 3000000u));
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        TEST_CHECK((st.faults & FAULT_BIT_MOTOR_CIA402) != 0u);
        TEST_EQ(st.verify_fail, 1);
        TEST_CHECK((amr_motor_get_fault() & FAULT_BIT_MOTOR_CIA402) != 0u);
        /* 右轮不受影响 —— 故障是**按台**的。
           ⚠️ 必须**等它自己跑完**再看：左轮在约 200 ms 处（模式回读）就报故障，
              此刻右轮还走在序列中间，立刻断言会把"还没跑完"误判成"被连累了"。 */
        TEST_CHECK(run_until(AMR_MOTOR_WALK_RIGHT, AMR_MOTOR_ST_READY, &t, 3000000u));
        amr_motor_read_status(AMR_MOTOR_WALK_RIGHT, &st);
        TEST_EQ((int)st.state, (int)AMR_MOTOR_ST_READY);
    }

    /* ---------- 加速度写不进去 ⇒ 致命 ---------- */
    TEST_BEGIN("0x6083 回读不符：判故障（实测里它就是'电机不动'的根因）");
    reset_all();
    s_fd[1].acc_stuck = true;
    {
        amr_time_us_t  t = start_walk_pair();
        amr_motor_status_t st;

        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_FAULT, &t, 3000000u));
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        TEST_EQ(st.verify_fail, 1);
        TEST_CHECK((st.faults & FAULT_BIT_MOTOR_CIA402) != 0u);
    }

    /* ---------- 进不了 OP_EN ⇒ 5 s 后致命 ---------- */
    TEST_BEGIN("使能后进不了 OP_EN：等满时限再报故障，不带病继续跑");
    reset_all();
    s_fd[1].stuck_ready = true;
    {
        amr_time_us_t  t    = start_walk_pair();
        const amr_time_us_t t0 = t;

        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_FAULT, &t, 8000000u));
        /* 必须**真的等过**那 5 s，而不是早早在某个中间态就放弃 */
        TEST_CHECK(amr_time_diff(t, t0) >= 5000000u);
        {
            amr_motor_status_t st;
            amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
            TEST_EQ(st.status_word, 0x4233);      /* 停在 Switched on，如实记下 */
            TEST_CHECK((st.faults & FAULT_BIT_MOTOR_CIA402) != 0u);
        }
    }

    /* ---------- 收不到响应 ⇒ SDO 超时 ---------- */
    TEST_BEGIN("驱动器不回应：SDO 超时后判故障（不在原地无限重试）");
    reset_all();
    s_fd[1].respond = false;
    {
        amr_time_us_t  t = start_walk_pair();
        amr_motor_status_t st;

        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_FAULT, &t, 3000000u));
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        TEST_CHECK(st.sdo_fail > 0u);
        TEST_CHECK((st.faults & FAULT_BIT_MOTOR_CIA402) != 0u);
    }

    /* ---------- 在线判据（2026-10-08 台架修正） ---------- */
    TEST_BEGIN("不发心跳但 SDO 通 ⇒ 仍在线（实测这四台根本不发心跳）");
    reset_all();
    {
        amr_time_us_t      t = 1000u;
        amr_motor_status_t st;

        /* 一帧心跳都不喂：只靠序列与状态字轮询的 SDO 响应 */
        TEST_EQ(amr_motor_start((1u << AMR_MOTOR_WALK_LEFT) |
                                (1u << AMR_MOTOR_WALK_RIGHT), t), AMR_OK);
        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_READY, &t, 8000000u));

        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        TEST_CHECK(st.online);          /* ⇐ 靠 SDO 响应，不是靠心跳 */
        TEST_CHECK(!st.hb_seen);        /* 确认真的没收到过心跳 */
        TEST_CHECK((st.faults & FAULT_BIT_MOTOR_OFFLINE) == 0u);
    }

    TEST_BEGIN("彻底不应答 ⇒ 判离线 + 兜底发 0，且**限流**（不能每毫秒一帧）");
    reset_all();
    {
        amr_time_us_t      t = start_walk_pair();
        amr_motor_status_t st;

        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_READY, &t, 3000000u));

        /* 让驱动器彻底闭嘴：连 SDO 也不回（心跳本来就没发） */
        s_fd[1].respond = false;
        s_rpdo3_n = 0u;
        advance(&t, 4000000u);

        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        TEST_CHECK(!st.online);
        TEST_CHECK((st.faults & FAULT_BIT_MOTOR_OFFLINE) != 0u);
        /* 看不到它就不再驱动它 —— 朝安全方向猜。
           ⚠️ 必须**先判空再索引**：断言失败不会中断用例，
              `s_rpdo3[s_rpdo3_n - 1u]` 在 s_rpdo3_n == 0 时是 s_rpdo3[0xFFFFFFFF]
              —— 越界读会段错误，把"一条断言失败"变成"整个测试崩掉"。 */
        TEST_CHECK(s_rpdo3_n > 0u);
        if (s_rpdo3_n > 0u) {
            TEST_EQ(s_rpdo3[s_rpdo3_n - 1u].id, 0x401);
            TEST_EQ(s_rpdo3[s_rpdo3_n - 1u].value, 0);
        }
        /* ⚠️ 限流：离线窗口约 1 s、间隔 100 ms ⇒ 十几帧。
           若忘了限流，1 ms 任务下这里是 4000 帧（两台 8000 帧/s）。 */
        TEST_CHECK(s_rpdo3_n <= 40u);

        /* 恢复应答 ⇒ 离线位自动清掉（不是锁存到重启） */
        s_fd[1].respond = true;
        advance(&t, 1200000u);
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        TEST_CHECK(st.online);
        TEST_CHECK((st.faults & FAULT_BIT_MOTOR_OFFLINE) == 0u);
    }

    /* ---------- 运行中驱动器报故障 ---------- */
    TEST_BEGIN("READY 后轮询状态字：驱动器侧报故障要能看出来");
    reset_all();
    {
        amr_time_us_t  t = start_walk_pair();
        amr_motor_status_t st;

        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_READY, &t, 3000000u));

        s_fd[1].sw = 0x5237u | 0x0008u;        /* bit3 = 故障 */
        advance_hb(&t, 1200000u, 1u);          /* 轮询周期 500 ms */
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        TEST_CHECK((st.faults & FAULT_BIT_MOTOR_CIA402) != 0u);

        s_fd[1].sw = 0x5237u;                  /* 恢复了 */
        advance_hb(&t, 1200000u, 1u);
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        TEST_CHECK((st.faults & FAULT_BIT_MOTOR_CIA402) == 0u);
    }

    /* ---------- EMCY ---------- */
    TEST_BEGIN("EMCY 帧：置故障位");
    reset_all();
    {
        amr_time_us_t t = start_walk_pair();
        amr_can_frame_t f;
        amr_motor_status_t st;

        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_READY, &t, 3000000u));

        f.id  = 0x082u;
        f.dlc = 8u;
        (void)memset(f.data, 0, sizeof(f.data));
        f.data[0] = 0x12;
        f.data[1] = 0x34;
        amr_canopen_rx(&f, t);

        amr_motor_read_status(AMR_MOTOR_WALK_RIGHT, &st);
        TEST_CHECK((st.faults & FAULT_BIT_MOTOR_EMCY) != 0u);
    }

    /* ---------- restart ---------- */
    TEST_BEGIN("restart：从故障恢复，并重新走完整序列");
    reset_all();
    s_fd[1].stuck_ready = true;              /* 先制造"进不了 OP_EN" */
    {
        amr_time_us_t      t = start_walk_pair();
        amr_motor_status_t st;

        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_FAULT, &t, 8000000u));

        s_fd[1].stuck_ready = false;         /* 修好驱动器再重启 ⇒ 应回到 READY */
        TEST_EQ(amr_motor_restart(AMR_MOTOR_WALK_LEFT, t), AMR_OK);
        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT, AMR_MOTOR_ST_READY, &t, 3000000u));

        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &st);
        TEST_EQ((int)st.state, (int)AMR_MOTOR_ST_READY);
        TEST_CHECK((st.faults & FAULT_BIT_MOTOR_CIA402) == 0u);
        TEST_EQ(st.status_word, 0x5237);
        TEST_EQ(st.mode_actual, 3);
    }

    TEST_BEGIN("ESTOP: fresh stop proof, wheel release stays until explicit recovery epoch");
    reset_all();
    {
        amr_time_us_t t=start_walk_pair();amr_motor_status_t st;
        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT,AMR_MOTOR_ST_READY,&t,3000000u));
        TEST_CHECK(run_until(AMR_MOTOR_WALK_RIGHT,AMR_MOTOR_ST_READY,&t,3000000u));
        s_fd[1].velocity=100;s_fd[2].velocity=100;
        unsigned before=s_fd[1].release_writes;
        unsigned enables=s_fd[1].enable_writes;
        amr_motor_walk_estop(true,1,t);
        advance(&t,200000u);
        TEST_EQ(s_fd[1].release_writes,before); /* no torque removal while moving */
        s_fd[1].velocity=s_fd[2].velocity=0;
        advance(&t,1200000u);
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);
        TEST_CHECK(st.walk_release_verified && st.walk_release_inhibited);
        TEST_EQ(st.status_word&0x6f,0x21);
        TEST_EQ(s_fd[1].release_writes,before+1);
        const int32_t nonzero[2]={1,-1};
        TEST_EQ(amr_motor_set_walk_targets(nonzero),AMR_ERR_NOT_READY);
        TEST_EQ(amr_motor_set_target(AMR_MOTOR_WALK_LEFT,1),AMR_ERR_NOT_READY);
        TEST_EQ(amr_motor_restart(AMR_MOTOR_WALK_LEFT,t),AMR_ERR_NOT_READY);
        amr_motor_walk_estop(false,1,t);advance(&t,2500000u);
        TEST_EQ(s_fd[1].enable_writes,enables); /* suppress OP_EN self-healing */
        TEST_EQ(s_fd[3].release_writes,0);TEST_EQ(s_fd[4].release_writes,0);
        for(unsigned i=0;i<3000;i++){
            amr_motor_walk_estop(false,2,t);tick(t);t+=1000;
        }
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);
        TEST_CHECK(!st.walk_release_inhibited && !st.walk_release_verified);
        TEST_EQ(st.state,AMR_MOTOR_ST_READY);TEST_EQ(st.status_word&0x6f,0x27);
        TEST_EQ(s_fd[1].enable_writes,enables+1);
        TEST_EQ(amr_motor_set_walk_targets(nonzero),AMR_OK);
    }
    TEST_BEGIN("ESTOP held during boot: no enable and released status must be verified");
    reset_all();
    {
        amr_time_us_t t=start_walk_pair();amr_motor_status_t st;
        amr_motor_walk_estop(true,1,t);advance(&t,1500000u);
        amr_motor_read_status(AMR_MOTOR_WALK_RIGHT,&st);
        TEST_CHECK(st.walk_release_verified);TEST_EQ(s_fd[2].enable_writes,0);
        TEST_EQ(st.faults,0);
    }
    TEST_BEGIN("Release ACK alone is insufficient: bad status remains blocked and faults");
    reset_all();
    {
        amr_time_us_t t=start_walk_pair();amr_motor_status_t st;
        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT,AMR_MOTOR_ST_READY,&t,3000000u));
        s_fd[1].ignore_release=true;
        unsigned enables=s_fd[1].enable_writes;
        amr_motor_walk_estop(true,1,t);advance(&t,11000000u);
        amr_motor_walk_estop(false,2,t);advance(&t,100000u);
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);
        TEST_CHECK(st.walk_release_inhibited && !st.walk_release_verified);
        TEST_CHECK(st.faults&FAULT_BIT_MOTOR_STOP_UNCONFIRMED);
        TEST_EQ(s_fd[1].enable_writes,enables);
    }
    TEST_BEGIN("Release communication loss: no false success, no re-enable");
    reset_all();
    {
        amr_time_us_t t=start_walk_pair();amr_motor_status_t st;
        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT,AMR_MOTOR_ST_READY,&t,3000000u));
        s_fd[1].respond=false;unsigned enables=s_fd[1].enable_writes;
        amr_motor_walk_estop(true,1,t);advance(&t,11000000u);
        amr_motor_walk_estop(false,2,t);
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);
        TEST_CHECK(st.walk_release_inhibited && !st.walk_release_verified);
        TEST_CHECK(st.faults&FAULT_BIT_MOTOR_STOP_UNCONFIRMED);
        TEST_EQ(s_fd[1].enable_writes,enables);
    }

    TEST_BEGIN("normal STOP: fresh SDO replaces old moving TPDO; signed tolerance boundaries");
    {
        const int32_t speeds[]={AMR_MOTOR_STOP_SPEED_RAW,-AMR_MOTOR_STOP_SPEED_RAW,
            AMR_MOTOR_STOP_SPEED_RAW+1,-AMR_MOTOR_STOP_SPEED_RAW-1,INT32_MIN};
        for(unsigned k=0;k<sizeof(speeds)/sizeof(speeds[0]);k++){
            reset_all();amr_time_us_t t=start_walk_pair();
            TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT,AMR_MOTOR_ST_READY,&t,3000000u));
            amr_can_frame_t old={.id=0x281u,.dlc=8u,.data={0,0,0,0,0x40,0x0d,0x03,0}};
            amr_canopen_rx(&old,t); /* Old actual velocity=200000; no later TPDO. */
            s_fd[1].velocity=speeds[k];
            amr_motor_stop_verified(1u<<AMR_MOTOR_WALK_LEFT,t);
            for(unsigned i=0;i<500;i++){t+=1000;feed_hb(1,t);feed_hb(2,t);tick(t);}
            amr_motor_status_t st;amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);
            TEST_EQ(st.target_cmd,0);TEST_CHECK(st.velocity_sdo_seen);
            TEST_EQ(st.velocity,200000); /* Cache is retained, but not trusted over fresh SDO. */
            TEST_EQ(st.stop_pending,k>=2u);
            TEST_EQ(st.stop_shutdown_n,0);
            TEST_EQ(st.faults&FAULT_BIT_MOTOR_STOP_UNCONFIRMED,0);
        }
    }
    TEST_BEGIN("normal STOP: cached pre-request zeros cannot prove a new stop");
    reset_all();
    {
        amr_time_us_t t=start_walk_pair();amr_motor_status_t st;
        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT,AMR_MOTOR_ST_READY,&t,3000000u));
        amr_motor_stop_verified(1u<<AMR_MOTOR_WALK_LEFT,t);
        for(unsigned i=0;i<500;i++){t+=1000;feed_hb(1,t);feed_hb(2,t);tick(t);}
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);TEST_CHECK(!st.stop_pending);
        s_fd[1].respond=false;
        amr_motor_stop_verified(1u<<AMR_MOTOR_WALK_LEFT,t);
        for(unsigned i=0;i<200;i++){t+=1000;feed_hb(1,t);feed_hb(2,t);tick(t);}
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);TEST_CHECK(st.stop_pending);
        s_fd[1].respond=true;s_fd[1].velocity=-AMR_MOTOR_STOP_SPEED_RAW;
        for(unsigned i=0;i<800;i++){t+=1000;feed_hb(1,t);feed_hb(2,t);tick(t);}
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);
        TEST_CHECK(!st.stop_pending);TEST_EQ(st.stop_shutdown_n,0);
    }

    TEST_BEGIN("normal STOP: long-idle TPDO must not outrank fresh zero SDO");
    {
        const uint32_t gaps[]={UINT32_C(2147480000),UINT32_C(2147488000),
            UINT32_C(2200000000),UINT32_C(4200000000)};
        for(unsigned k=0;k<sizeof(gaps)/sizeof(gaps[0]);k++){
            reset_all();amr_time_us_t t=start_walk_pair();amr_motor_status_t st;
            TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT,AMR_MOTOR_ST_READY,&t,3000000u));
            amr_can_frame_t old={.id=0x281u,.dlc=8u};
            /* Both stale zero and stale moving PDO must be excluded before
             * comparing timestamps. The real drive still answers with zero. */
            if(k%2u){old.data[4]=0x40u;old.data[5]=0x0du;old.data[6]=0x03u;}
            amr_canopen_rx(&old,t);
            t+=gaps[k];
            amr_motor_enable_velocity_poll(true);
            amr_motor_stop_verified(1u,t);
            for(unsigned i=0;i<12000u;i++){t+=1000u;feed_hb(1u,t);feed_hb(2u,t);tick(t);}
            amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);
            TEST_EQ(st.target_cmd,0);TEST_EQ(st.velocity_sdo,0);
            TEST_CHECK(st.velocity_sdo_seen);
            TEST_CHECK(amr_time_diff(t,st.last_velocity_sdo)<AMR_MOTOR_STOP_SAMPLE_TTL_US);
            TEST_CHECK(!st.stop_pending);TEST_EQ(st.stop_shutdown_n,0);
            TEST_EQ(st.faults&FAULT_BIT_MOTOR_STOP_UNCONFIRMED,0);
        }
    }
    TEST_BEGIN("normal STOP: fresh SDO proof remains valid across clock wrap");
    reset_all();
    {
        amr_time_us_t t=start_walk_pair();amr_motor_status_t st;
        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT,AMR_MOTOR_ST_READY,&t,3000000u));
        t=UINT32_MAX-20000u;
        amr_can_frame_t old={.id=0x281u,.dlc=8u,.data={0,0,0,0,0x40,0x0d,0x03,0}};
        amr_canopen_rx(&old,t-200000u);
        amr_motor_stop_verified(1u,t);
        for(unsigned i=0;i<500u;i++){t+=1000u;feed_hb(1u,t);feed_hb(2u,t);tick(t);}
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);
        TEST_CHECK(t<500000u);TEST_CHECK(!st.stop_pending);
        TEST_EQ(st.stop_shutdown_n,0);TEST_EQ(st.faults&FAULT_BIT_MOTOR_STOP_UNCONFIRMED,0);
    }
    TEST_BEGIN("normal STOP: new moving PDO defeats fresh but older zero SDO");
    reset_all();
    {
        amr_time_us_t t=start_walk_pair();amr_motor_status_t st;
        TEST_CHECK(run_until(AMR_MOTOR_WALK_LEFT,AMR_MOTOR_ST_READY,&t,3000000u));
        amr_motor_stop_verified(1u,t);
        for(unsigned i=0;i<500u;i++){
            t+=1000u;feed_hb(1u,t);feed_hb(2u,t);
            amr_can_frame_t moving={.id=0x281u,.dlc=8u,.data={0,0,0,0,0x40,0x0d,0x03,0}};
            amr_canopen_rx(&moving,t);tick(t);
        }
        amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&st);
        TEST_EQ(st.target_cmd,0);TEST_EQ(st.velocity_sdo,0);
        TEST_CHECK(st.velocity_sdo_seen && st.stop_pending);
        TEST_EQ(st.stop_shutdown_n,0);
    }

    /* ---------- 参数校验与边界 ---------- */
    TEST_BEGIN("参数校验：空掩码/未实测通道一律拒绝");
    reset_all();
    {
        amr_time_us_t t = 1000u;

        TEST_EQ(amr_motor_start(0u, t), AMR_ERR_PARAM);
        /* node3/4 已于 2026-10-08 读出通道（can-protocol.md §6.3.7）并由
           `AMR_MOTOR_ALLOW_MECH_ROLES` 放开 ⇒ 现在**会受理**（受理 ≠ 使能完成：
           序列跑完、状态字进 OP_EN 才算 READY）。 */
        TEST_EQ(amr_motor_start(1u << AMR_MOTOR_LIFT, t), AMR_OK);
        TEST_EQ(amr_motor_start((1u << AMR_MOTOR_WALK_LEFT) | (1u << AMR_MOTOR_ROTATE), t), AMR_OK);
        /* 上面那次被拒 ⇒ 左轮不该处于已启动状态 */
        TEST_EQ(amr_motor_set_target(AMR_MOTOR_WALK_LEFT, 0), AMR_ERR_NOT_READY);
        /* 没启动过的角色也不参与故障聚合 */
        TEST_EQ(amr_motor_get_fault(), 0);

        amr_motor_read_status(AMR_MOTOR_WALK_LEFT, NULL);   /* 不崩 */
        TEST_CHECK(1);
    }
}
