/**
 * @file    test_canopen.c
 * @brief   L1 CANopen 帧层单测 —— 发出去的每一字节、以及没响应时的行为。
 *
 * 为什么这层必须上单测：**台架上你只能看到"电机不动"**，看不到
 * "cmd 字节少了一个 0x20"、"索引高低字节写反了"、"超时后没重试"。
 * 而这几处都会表现为同一个现场症状。
 *
 * 假总线只记帧、不回话 —— 响应由用例手工喂进 `amr_canopen_rx()`，
 * 于是"驱动器怎么答"完全可控，包括**不答**。
 */
#include "amr_test.h"
#include "canopen.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* 假总线                                                              */
/* ------------------------------------------------------------------ */

#define FAKE_MAX  16

typedef struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  data[8];
} fake_frame_t;

static fake_frame_t s_tx[FAKE_MAX];
static unsigned     s_tx_n;
static amr_rc_t     s_tx_rc;      /**< 非 AMR_OK 时模拟"邮箱满" */

static amr_rc_t fake_send(uint32_t id, const uint8_t *data, uint8_t dlc)
{
    unsigned i;

    if (s_tx_rc != AMR_OK) {
        return s_tx_rc;
    }
    if (s_tx_n >= FAKE_MAX) {
        return AMR_ERR_BUSY;
    }

    s_tx[s_tx_n].id  = id;
    s_tx[s_tx_n].dlc = dlc;
    for (i = 0u; i < 8u; i++) {
        s_tx[s_tx_n].data[i] = (i < dlc) ? data[i] : 0u;
    }
    s_tx_n++;
    return AMR_OK;
}

static const amr_canopen_bus_ops_t s_fake_ops = { .send = fake_send };
static amr_time_us_t s_diag_time;
static amr_time_us_t fake_diag_clock(void) { return s_diag_time; }

/* ------------------------------------------------------------------ */
/* 上行回调记录                                                        */
/* ------------------------------------------------------------------ */

static unsigned s_fb_n;
static uint8_t  s_fb_node;
static int32_t  s_fb_pos;
static int32_t  s_fb_vel;

static unsigned s_hb_n;
static uint8_t  s_hb_node;
static uint8_t  s_hb_state;

static unsigned s_emcy_n;
static uint8_t  s_emcy_node;
static uint8_t  s_emcy_data[8];

static unsigned s_done_n;

static void on_feedback(uint8_t node, const amr_canopen_feedback_t *fb, amr_time_us_t now)
{
    (void)now;
    s_fb_n++;
    s_fb_node = node;
    s_fb_pos  = fb->position_inc;
    s_fb_vel  = fb->velocity;
}

static void on_heartbeat(uint8_t node, uint8_t state, amr_time_us_t now)
{
    (void)now;
    s_hb_n++;
    s_hb_node  = node;
    s_hb_state = state;
}

static void on_emcy(uint8_t node, const uint8_t data[8], amr_time_us_t now)
{
    (void)now;
    s_emcy_n++;
    s_emcy_node = node;
    (void)memcpy(s_emcy_data, data, 8u);
}

static void on_sdo_done(uint8_t node)
{
    (void)node;
    s_done_n++;
}

/* ------------------------------------------------------------------ */
/* 通用                                                                */
/* ------------------------------------------------------------------ */

static void reset_all(void)
{
    const amr_canopen_listener_t l = {
        on_feedback, on_heartbeat, on_emcy, on_sdo_done
    };

    s_tx_n  = 0u;
    s_tx_rc = AMR_OK;
    s_fb_n = s_hb_n = s_emcy_n = s_done_n = 0u;

    amr_canopen_init(&s_fake_ops);
    amr_canopen_set_listener(&l);
}

static void mk_frame(amr_can_frame_t *f, uint32_t id, uint8_t dlc)
{
    unsigned i;

    f->id  = id;
    f->dlc = dlc;
    for (i = 0u; i < 8u; i++) {
        f->data[i] = 0u;
    }
}

/** 造一个 SDO 响应帧：cmd + index + sub + 4 字节数据。 */
static void mk_sdo_rsp(amr_can_frame_t *f, uint8_t node, uint8_t cmd,
                       uint16_t index, uint8_t sub, int32_t value)
{
    const uint32_t u = (uint32_t)value;

    mk_frame(f, AMR_CO_COB_SDO_RSP(node), 8u);
    f->data[0] = cmd;
    f->data[1] = (uint8_t)(index & 0xFFu);
    f->data[2] = (uint8_t)((index >> 8) & 0xFFu);
    f->data[3] = sub;
    f->data[4] = (uint8_t)(u & 0xFFu);
    f->data[5] = (uint8_t)((u >> 8) & 0xFFu);
    f->data[6] = (uint8_t)((u >> 16) & 0xFFu);
    f->data[7] = (uint8_t)((u >> 24) & 0xFFu);
}

/* ================================================================== */
/* 用例                                                                */
/* ================================================================== */

void test_canopen(void)
{
    amr_can_frame_t f;

    /* ---------- COB-ID 反解 ---------- */
    TEST_BEGIN("COB-ID 反解：四个通道各自认领自己的 ID，SYNC 不属于任何节点");
    TEST_EQ(amr_canopen_node_of_rpd03(0x401u), 1);
    TEST_EQ(amr_canopen_node_of_rpd03(0x404u), 4);
    TEST_EQ(amr_canopen_node_of_rpd03(0x405u), 0);   /* 本车只有 4 台 */
    TEST_EQ(amr_canopen_node_of_tpdo2(0x281u), 1);
    TEST_EQ(amr_canopen_node_of_tpdo2(0x284u), 4);
    TEST_EQ(amr_canopen_node_of_sdo_rsp(0x581u), 1);
    TEST_EQ(amr_canopen_node_of_hb(0x702u), 2);
    TEST_EQ(amr_canopen_node_of_emcy(0x081u), 1);
    /* ⚠️ 0x080 是 SYNC，不是 "node0 的 EMCY" —— 下界必须从 base+1 起 */
    TEST_EQ(amr_canopen_node_of_emcy(0x080u), 0);
    /* 串台：RPDO3 的 ID 不能被 TPDO2 认领 */
    TEST_EQ(amr_canopen_node_of_tpdo2(0x401u), 0);
    TEST_EQ(amr_canopen_node_of_sdo_rsp(0x601u), 0);  /* 那是请求方向 */

    /* ---------- RPDO3 下发 ---------- */
    TEST_BEGIN("RPDO3：4 字节小端、COB-ID 正确、负值原样（本层不做符号映射）");
    reset_all();
    TEST_EQ(amr_canopen_send_target(2u, 52429), AMR_OK);
    TEST_EQ(s_tx_n, 1);
    TEST_EQ(s_tx[0].id, 0x402);
    TEST_EQ(s_tx[0].dlc, 4);
    TEST_EQ(s_tx[0].data[0], 0xCD);   /* 52429 = 0x0000CCCD ⇒ LE 低字节 0xCD */
    TEST_EQ(s_tx[0].data[1], 0xCC);
    TEST_EQ(s_tx[0].data[2], 0x00);
    TEST_EQ(s_tx[0].data[3], 0x00);

    TEST_EQ(amr_canopen_send_target(1u, -52429), AMR_OK);
    TEST_EQ(s_tx[1].id, 0x401);
    TEST_EQ(s_tx[1].data[0], 0x33);   /* -52429 = 0xFFFF3333 */
    TEST_EQ(s_tx[1].data[1], 0x33);
    TEST_EQ(s_tx[1].data[2], 0xFF);
    TEST_EQ(s_tx[1].data[3], 0xFF);

    TEST_EQ(amr_canopen_send_target(0u, 0), AMR_ERR_PARAM);   /* 节点 0 非法 */
    TEST_EQ(amr_canopen_send_target(5u, 0), AMR_ERR_PARAM);

    /* 邮箱满：失败要计数，且**不能被当成已发出** */
    s_tx_rc = AMR_ERR_BUSY;
    s_tx_n  = 0u;
    TEST_EQ(amr_canopen_send_target(1u, 1), AMR_ERR_BUSY);
    TEST_EQ(s_tx_n, 0);
    {
        amr_canopen_stats_t st;
        amr_canopen_get_stats(&st);
        TEST_CHECK(st.target_tx > 0u);
        TEST_EQ(st.target_fail, 1);
    }

    /* 未绑发送口 */
    amr_canopen_init(NULL);
    TEST_EQ(amr_canopen_send_target(1u, 0), AMR_ERR_NOT_READY);

    TEST_BEGIN("RPDO失败诊断：节点、返回码、时间与恢复不改变旧记录");
    {
        amr_co_target_diag_t diag;
        reset_all();
        amr_canopen_get_target_diag(NULL);
        amr_canopen_get_target_diag(&diag);
        TEST_EQ(diag.total, 0u);
        TEST_EQ(diag.history[0].node, 0u);
        s_tx_rc = AMR_ERR_BUSY;
        TEST_EQ(amr_canopen_send_target(3u, 0), AMR_ERR_BUSY);
        amr_canopen_get_target_diag(&diag);
        TEST_EQ(diag.total, 1u);
        TEST_EQ(diag.by_node[2], 1u);
        TEST_EQ(diag.busy, 1u);
        TEST_EQ(diag.other, 0u);
        TEST_EQ(diag.history[0].node, 3u);
        TEST_EQ(diag.history[0].rc, AMR_ERR_BUSY);
        TEST_CHECK(!diag.history[0].stamp_valid);

        amr_canopen_set_diag_clock(fake_diag_clock);
        s_diag_time = 0u; /* time zero is valid when a clock exists. */
        s_tx_rc = AMR_ERR_IO;
        TEST_EQ(amr_canopen_send_target(2u, -42), AMR_ERR_IO);
        amr_canopen_get_target_diag(&diag);
        TEST_EQ(diag.total, 2u);
        TEST_EQ(diag.by_node[1], 1u);
        TEST_EQ(diag.other, 1u);
        TEST_EQ(diag.history[1].seq, 2u);
        TEST_EQ(diag.history[1].node, 2u);
        TEST_EQ(diag.history[1].value, -42);
        TEST_EQ(diag.history[1].rc, AMR_ERR_IO);
        TEST_CHECK(diag.history[1].stamp_valid);
        TEST_EQ(diag.history[1].stamp, 0u);
        s_tx_rc = AMR_OK;
        TEST_EQ(amr_canopen_send_target(2u, 0), AMR_OK);
        TEST_EQ(amr_canopen_send_target(0u, 0), AMR_ERR_PARAM);
        amr_canopen_get_target_diag(&diag);
        TEST_EQ(diag.total, 2u); /* success and invalid-node checks don't add failures. */
        TEST_EQ(diag.history[1].value, -42);

        for (unsigned i = 0u; i < 5u; ++i) {
            s_diag_time = (i == 0u) ? UINT32_MAX : i;
            s_tx_rc = AMR_ERR_BUSY;
            TEST_EQ(amr_canopen_send_target(4u, (int32_t)i), AMR_ERR_BUSY);
        }
        amr_canopen_get_target_diag(&diag);
        TEST_EQ(diag.total, 7u);
        TEST_EQ(diag.by_node[3], 5u);
        TEST_EQ(diag.busy, 6u);
        TEST_EQ(diag.other, 1u);
        TEST_EQ(diag.history[2].seq, 7u);
        TEST_EQ(diag.history[2].value, 4);
        TEST_EQ(diag.history[2].stamp, 4u);
        TEST_EQ(diag.history[3].seq, 4u); /* oldest surviving event after wrap. */
        {
            amr_canopen_stats_t stats;
            amr_canopen_get_stats(&stats);
            TEST_EQ(stats.target_fail, diag.total);
        }
        amr_canopen_init(NULL);
        TEST_EQ(amr_canopen_send_target(1u, 0), AMR_ERR_NOT_READY);
        amr_canopen_get_target_diag(&diag);
        TEST_EQ(diag.total, 0u);
        reset_all();
        s_tx_rc = AMR_ERR_TIMEOUT;
        TEST_EQ(amr_canopen_send_target(1u, 99), AMR_ERR_TIMEOUT);
        amr_canopen_get_target_diag(&diag);
        TEST_EQ(diag.history[0].rc, AMR_ERR_TIMEOUT);
        TEST_CHECK(!diag.history[0].stamp_valid); /* init also clears the injected clock. */
    }

    /* ---------- SDO 写：报文字节 ---------- */
    TEST_BEGIN("SDO 写：cmd/索引/子索引/值 的字节布局，及 0x60 确认");
    reset_all();
    /* 0x6083 = 107374（§6.3.4 的梯形加速度修正值） */
    TEST_EQ(amr_canopen_sdo_write_u32(1u, 0x6083u, 0u, 107374u, 4u, 1000u), AMR_OK);
    TEST_EQ(s_tx_n, 1);
    TEST_EQ(s_tx[0].id, 0x601);
    TEST_EQ(s_tx[0].dlc, 8);
    TEST_EQ(s_tx[0].data[0], 0x23);   /* 加速下载、4 字节 */
    TEST_EQ(s_tx[0].data[1], 0x83);   /* 索引低字节在前 */
    TEST_EQ(s_tx[0].data[2], 0x60);
    TEST_EQ(s_tx[0].data[3], 0x00);
    TEST_EQ(s_tx[0].data[4], 0x6E);   /* 107374 = 0x0001A36E */
    TEST_EQ(s_tx[0].data[5], 0xA3);
    TEST_EQ(s_tx[0].data[6], 0x01);
    TEST_EQ(s_tx[0].data[7], 0x00);

    TEST_EQ(amr_canopen_sdo_state(1u), AMR_CO_SDO_BUSY);
    /* 在途时再发要 BUSY —— 上层靠这个排期，不能悄悄覆盖 */
    TEST_EQ(amr_canopen_sdo_write_u32(1u, 0x6060u, 0u, 3u, 1u, 1100u), AMR_ERR_BUSY);
    /* 其它节点不受影响 */
    TEST_EQ(amr_canopen_sdo_write_u32(2u, 0x6060u, 0u, 3u, 1u, 1100u), AMR_OK);
    TEST_EQ(s_tx[1].id, 0x602);
    TEST_EQ(s_tx[1].data[0], 0x2F);   /* 1 字节写 */
    TEST_EQ(s_tx[1].data[4], 0x03);

    mk_sdo_rsp(&f, 1u, 0x60u, 0x6083u, 0u, 0);
    amr_canopen_rx(&f, 1200u);
    TEST_EQ(amr_canopen_sdo_state(1u), AMR_CO_SDO_DONE);
    TEST_EQ(s_done_n, 1);
    {
        int32_t  v  = -1;
        uint8_t  sz = 0u;
        uint32_t ab = 123u;

        TEST_EQ(amr_canopen_sdo_take_result(1u, &v, &sz, &ab), AMR_OK);
        TEST_EQ(ab, 0);                 /* 0 = 无中止码 */
        TEST_EQ(sz, 4);
        TEST_EQ(amr_canopen_sdo_state(1u), AMR_CO_SDO_IDLE);  /* 已消费 */
        TEST_EQ(amr_canopen_sdo_take_result(1u, &v, &sz, &ab), AMR_ERR_STATE);
    }

    /* ---------- SDO 读 ---------- */
    TEST_BEGIN("SDO 读：0x40 请求；0x43/0x4B 响应的字节数判定与零扩展");
    reset_all();
    TEST_EQ(amr_canopen_sdo_read_u32(3u, 0x6041u, 0u, 2000u), AMR_OK);
    TEST_EQ(s_tx[0].id, 0x603);
    TEST_EQ(s_tx[0].data[0], 0x40);   /* 加速上传请求 */
    TEST_EQ(s_tx[0].data[1], 0x41);
    TEST_EQ(s_tx[0].data[2], 0x60);
    TEST_EQ(s_tx[0].data[3], 0x00);
    TEST_EQ(s_tx[0].data[4], 0x00);   /* 请求里数据段必须为 0 */

    /* 状态字 0x5637（实测 OP_EN 时的值） */
    mk_sdo_rsp(&f, 3u, 0x43u, 0x6041u, 0u, 0x5637);
    amr_canopen_rx(&f, 2100u);
    {
        int32_t  v  = 0;
        uint8_t  sz = 0u;
        uint32_t ab = 0u;

        TEST_EQ(amr_canopen_sdo_take_result(3u, &v, &sz, &ab), AMR_OK);
        TEST_EQ(v, 0x5637);
        TEST_EQ(sz, 4);
        TEST_EQ(ab, 0);
    }

    /* 2 字节读响应：0x4B ⇒ size=2，值零扩展 */
    reset_all();
    TEST_EQ(amr_canopen_sdo_read_u32(1u, 0x6072u, 0u, 3000u), AMR_OK);
    mk_sdo_rsp(&f, 1u, 0x4Bu, 0x6072u, 0u, 0x0C48);   /* 3144 */
    amr_canopen_rx(&f, 3100u);
    {
        int32_t  v  = -1;
        uint8_t  sz = 9u;
        uint32_t ab = 9u;

        TEST_EQ(amr_canopen_sdo_take_result(1u, &v, &sz, &ab), AMR_OK);
        TEST_EQ(v, 3144);
        TEST_EQ(sz, 2);
        TEST_EQ(ab, 0);
    }

    /* ---------- 中止响应 ---------- */
    TEST_BEGIN("SDO 中止：0x80 的中止码要原样带出来（不是笼统的'失败'）");
    reset_all();
    TEST_EQ(amr_canopen_sdo_write_u32(2u, 0x60FFu, 0u, 100u, 4u, 4000u), AMR_OK);
    /* 0x06010002 = "尝试写只读对象" 是常见码，用它验证 4 字节原样传出 */
    mk_sdo_rsp(&f, 2u, 0x80u, 0x60FFu, 0u, 0x06010002);
    amr_canopen_rx(&f, 4100u);
    TEST_EQ(amr_canopen_sdo_state(2u), AMR_CO_SDO_ERROR);
    {
        uint32_t ab = 0u;

        TEST_EQ(amr_canopen_sdo_take_result(2u, NULL, NULL, &ab), AMR_OK);
        TEST_EQ(ab, 0x06010002);
    }

    /* ---------- 索引不符的响应必须丢弃 ---------- */
    TEST_BEGIN("索引/子索引不符的响应：丢弃而不是当成本作业的结果");
    reset_all();
    TEST_EQ(amr_canopen_sdo_read_u32(1u, 0x6061u, 0u, 5000u), AMR_OK);
    mk_sdo_rsp(&f, 1u, 0x43u, 0x6041u, 0u, 0x1234);   /* 是别处的响应 */
    amr_canopen_rx(&f, 5100u);
    TEST_EQ(amr_canopen_sdo_state(1u), AMR_CO_SDO_BUSY);   /* 仍在等 */
    TEST_EQ(s_done_n, 0);
    mk_sdo_rsp(&f, 1u, 0x43u, 0x6061u, 0u, 3);             /* 真正的响应 */
    amr_canopen_rx(&f, 5200u);
    TEST_EQ(amr_canopen_sdo_state(1u), AMR_CO_SDO_DONE);
    {
        int32_t  v  = 0;
        uint8_t  sz = 0u;

        TEST_EQ(amr_canopen_sdo_take_result(1u, &v, &sz, NULL), AMR_OK);
        /* 0x6061 实际模式是 I8 ⇒ 由调用方自行 (int8_t) 解释，本层只零扩展 */
        TEST_EQ(v, 3);
        TEST_EQ(sz, 4);   /* 驱动器用 4 字节回 */
    }

    /* ---------- 超时与重试 ---------- */
    TEST_BEGIN("超时不答：重发 2 次后报超时，且不能永远挂着");
    reset_all();
    TEST_EQ(amr_canopen_sdo_write_u32(1u, 0x6072u, 0u, 3144u, 2u, 1000u), AMR_OK);
    TEST_EQ(s_tx_n, 1);

    amr_canopen_update(1000u + 49999u);              /* 差 1 us 未到 */
    TEST_EQ(s_tx_n, 1);
    TEST_EQ(amr_canopen_sdo_state(1u), AMR_CO_SDO_BUSY);

    amr_canopen_update(1000u + 50000u);              /* 到点 ⇒ 重发 1 */
    TEST_EQ(s_tx_n, 2);
    TEST_EQ(amr_canopen_sdo_state(1u), AMR_CO_SDO_BUSY);

    amr_canopen_update(51000u + 50000u);             /* 再超 ⇒ 重发 2 */
    TEST_EQ(s_tx_n, 3);
    TEST_EQ(amr_canopen_sdo_state(1u), AMR_CO_SDO_BUSY);

    amr_canopen_update(101000u + 50000u);            /* 重试用尽 ⇒ 报错 */
    TEST_EQ(s_tx_n, 3);
    TEST_EQ(amr_canopen_sdo_state(1u), AMR_CO_SDO_ERROR);
    TEST_EQ(s_done_n, 1);                            /* 失败也要通知 */
    {
        uint32_t ab = 0u;

        TEST_EQ(amr_canopen_sdo_take_result(1u, NULL, NULL, &ab), AMR_OK);
        TEST_EQ(ab, AMR_CO_SDO_ABORT_TIMEOUT);

        {
            amr_canopen_stats_t st;
            amr_canopen_get_stats(&st);
            TEST_EQ(st.sdo_retry, 2);
            TEST_EQ(st.sdo_timeout, 1);
        }
    }

    /* 超时后节点必须能立刻接新作业（否则一次丢包就永久瘫掉） */
    TEST_EQ(amr_canopen_sdo_write_u32(1u, 0x6060u, 0u, 3u, 1u, 200000u), AMR_OK);

    /* ---------- TPDO2 ---------- */
    TEST_BEGIN("TPDO2：位置/速度各 4 字节小端，负值要能正确解出");
    reset_all();
    mk_frame(&f, 0x281u, 8u);
    /* 位置 -655360（= -10 转 × 65536）：0xFFF60000 ⇒ LE 00 00 F6 FF
       速度 +52429（0x0000CCCD）        ⇒ LE CD CC 00 00 */
    f.data[0] = 0x00; f.data[1] = 0x00; f.data[2] = 0xF6; f.data[3] = 0xFF;
    f.data[4] = 0xCD; f.data[5] = 0xCC; f.data[6] = 0x00; f.data[7] = 0x00;
    amr_canopen_rx(&f, 6000u);
    TEST_EQ(s_fb_n, 1);
    TEST_EQ(s_fb_node, 1);
    TEST_EQ(s_fb_pos, -655360);
    TEST_EQ(s_fb_vel, 52429);

    /* DLC 不足：本车布局固定 8 字节，短的**不猜**，按未识别计 */
    mk_frame(&f, 0x282u, 6u);
    amr_canopen_rx(&f, 6100u);
    TEST_EQ(s_fb_n, 1);
    {
        amr_canopen_stats_t st;
        amr_canopen_get_stats(&st);
        TEST_EQ(st.rx_unknown, 1);
    }

    /* ---------- 心跳 / EMCY / SYNC ---------- */
    TEST_BEGIN("心跳是 node1/2 唯一可靠的在线依据；SYNC 计未识别");
    reset_all();
    mk_frame(&f, 0x701u, 1u);
    f.data[0] = 0x05u;                    /* Operational */
    amr_canopen_rx(&f, 7000u);
    TEST_EQ(s_hb_n, 1);
    TEST_EQ(s_hb_node, 1);
    TEST_EQ(s_hb_state, 0x05);

    mk_frame(&f, 0x080u, 0u);             /* SYNC：不处理 */
    amr_canopen_rx(&f, 7100u);
    TEST_EQ(s_hb_n, 1);

    mk_frame(&f, 0x081u, 8u);             /* EMCY */
    f.data[0] = 0x12; f.data[1] = 0x34; f.data[2] = 0x01;
    amr_canopen_rx(&f, 7200u);
    TEST_EQ(s_emcy_n, 1);
    TEST_EQ(s_emcy_node, 1);
    TEST_EQ(s_emcy_data[0], 0x12);
    TEST_EQ(s_emcy_data[2], 0x01);

    {
        amr_canopen_stats_t st;
        amr_canopen_get_stats(&st);
        TEST_EQ(st.rx_unknown, 1);        /* 只有 SYNC 那一帧 */
        TEST_EQ(st.rx_routed, 2);         /* 心跳 + EMCY */
    }

    /* 空指针不该崩 */
    TEST_BEGIN("空指针与非法参数：不崩、不误报");
    reset_all();
    amr_canopen_rx(NULL, 0u);
    TEST_EQ(amr_canopen_sdo_state(0u), AMR_CO_SDO_IDLE);
    TEST_EQ(amr_canopen_sdo_state(9u), AMR_CO_SDO_IDLE);
    TEST_EQ(amr_canopen_sdo_write_u32(1u, 0x1000u, 0u, 0u, 3u, 0u), AMR_ERR_PARAM);
    TEST_EQ(amr_canopen_sdo_write_u32(1u, 0x1000u, 0u, 0u, 0u, 0u), AMR_ERR_PARAM);
    TEST_EQ(amr_canopen_sdo_write_u32(0u, 0x1000u, 0u, 0u, 4u, 0u), AMR_ERR_PARAM);
    amr_canopen_set_listener(NULL);
    amr_canopen_get_stats(NULL);
    amr_canopen_update(0u);
    TEST_CHECK(1);
}
