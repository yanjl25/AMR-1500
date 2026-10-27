/**
 * @file    canopen.c
 * @brief   L1 CANopen 帧层实现 —— 见 interfaces/canopen.h 的分层说明与依据出处。
 *
 * 三条来自实测、直接决定本文件写法的结论：
 *
 *   1. **设定值只能走 RPDO3**（§6.3.2）。SDO 写 `0x60FF` 会被接受、随即被
 *      RPDO3 接收缓冲的 0 覆盖。⇒ `amr_canopen_send_target()` 是本层唯一能
 *      驱动电机的出口，SDO 只用于初始化与读状态。
 *
 *   2. **"被接受 ≠ 生效"**（§6.3.5：两笔写都回 OK，node2 却停在 Ready）。
 *      ⇒ 每个 SDO 作业都必须能报到**超时**，且上层必须回读确认，不能只看 OK。
 *
 *   3. **node1/2 静止时完全不发反馈**（§5）。⇒ 本层不因"没收到 TPDO2"判定离线，
 *      在线与否交给上层的**心跳**窗口 —— 本层只负责把心跳原样回调上去。
 *
 * 本文件属 `amr_core`：**不得包含 HAL / FreeRTOS**。总线发送经 ops 注入。
 */
#include "canopen.h"
#include "critical.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* 内部参数                                                            */
/* ------------------------------------------------------------------ */

/**
 * SDO 单次等待上限。
 *
 * 50 ms 的依据：250 kbit/s 上一个 8 字节加速传输的往返 << 1 ms，
 * 真正的等待来自驱动器内部处理（写 `0x6083` 这类参数可能触发存储）。
 * 取整数倍于调用粒度（1 ms），留足余量又不至于把初始化序列拖太久 ——
 * 按最坏 3 次尝试计，一个对象最多占用 150 ms。
 */
#define AMR_CO_SDO_TIMEOUT_US   50000u

/** 重发次数上限。总尝试 = 1 + 本值。总线丢单帧是可能的，连续丢则不重试到天亮。 */
#define AMR_CO_SDO_MAX_RETRY    2u

/**
 * SDO 作业槽 —— **每节点一个**。
 *
 * 为什么不做队列：上层（`motor_device`）的初始化序列本来就有严格时序
 * （§6.3.5：级间要留 500 ms），它必须知道"上一步成了没有"才能走下一步。
 * 给它一个队列反而要求它去对号，不如一个槽：**忙就返回 BUSY，由上层排期**。
 */
typedef struct {
    amr_canopen_sdo_state_t state;
    bool         is_write;
    uint16_t     index;
    uint8_t      sub;
    uint8_t      tx_size;      /**< 写：发出的字节数 */
    uint32_t     write_value;
    int32_t      read_value;   /**< 读：零扩展后的原始字节 */
    uint8_t      read_size;
    uint32_t     abort_code;
    amr_time_us_t sent_at;
    uint8_t      retry;
    bool send_deferred;
} sdo_slot_t;

static const amr_canopen_bus_ops_t *s_bus;
static amr_canopen_listener_t       s_listener;
static sdo_slot_t                   s_sdo[AMR_CO_NODE_MAX + 1u];  /* 下标即节点号 */
static amr_canopen_stats_t          s_stats;
static amr_co_target_diag_t s_target_diag;
static amr_time_us_t (*s_diag_clock)(void);

/* ------------------------------------------------------------------ */
/* 小工具                                                              */
/* ------------------------------------------------------------------ */

static bool node_ok(uint8_t node)
{
    return (node >= AMR_CO_NODE_MIN) && (node <= AMR_CO_NODE_MAX);
}

/**
 * @brief COB-ID → 节点号。
 *
 * ⚠️ 下界取 `base + NODE_MIN` 而不是 `base`：EMCY 的 base 是 `0x080`，
 *    而 `0x080` 是 **SYNC**、不属于任何节点。用 `base` 当上界会把 SYNC
 *    当成 node0 收进来。节点号从 1 起，所以返回 0 统一表示"不属于本通道"。
 */
static uint8_t node_of_base(uint32_t cob_id, uint32_t base)
{
    if ((cob_id < (base + AMR_CO_NODE_MIN)) || (cob_id > (base + AMR_CO_NODE_MAX))) {
        return 0u;
    }
    return (uint8_t)(cob_id - base);
}

uint8_t amr_canopen_node_of_rpd03(uint32_t cob_id)
{
    return node_of_base(cob_id, 0x400u);
}

uint8_t amr_canopen_node_of_tpdo2(uint32_t cob_id)
{
    return node_of_base(cob_id, 0x280u);
}

uint8_t amr_canopen_node_of_sdo_rsp(uint32_t cob_id)
{
    return node_of_base(cob_id, 0x580u);
}

uint8_t amr_canopen_node_of_hb(uint32_t cob_id)
{
    return node_of_base(cob_id, 0x700u);
}

uint8_t amr_canopen_node_of_emcy(uint32_t cob_id)
{
    return node_of_base(cob_id, 0x080u);
}

/** 小端取 32 位。CANopen 全线小端，这里集中一处，免得散落各地各写一遍。 */
static int32_t get_i32_le(const uint8_t *d)
{
    return (int32_t)((uint32_t)d[0]
                     | ((uint32_t)d[1] << 8)
                     | ((uint32_t)d[2] << 16)
                     | ((uint32_t)d[3] << 24));
}

static void put_i32_le(uint8_t *d, int32_t v)
{
    const uint32_t u = (uint32_t)v;

    d[0] = (uint8_t)(u & 0xFFu);
    d[1] = (uint8_t)((u >> 8) & 0xFFu);
    d[2] = (uint8_t)((u >> 16) & 0xFFu);
    d[3] = (uint8_t)((u >> 24) & 0xFFu);
}

/* ------------------------------------------------------------------ */
/* RPDO3                                                               */
/* ------------------------------------------------------------------ */

static void target_failed(uint8_t node, int32_t value, amr_rc_t rc, bool deferred)
{
    const amr_time_us_t stamp = (s_diag_clock != NULL) ? s_diag_clock() : 0u;
    amr_critical_enter();
    s_stats.target_fail++;
    amr_co_target_failure_t *event =
        &s_target_diag.history[s_target_diag.total % AMR_CO_TARGET_FAIL_HISTORY];
    s_target_diag.total++;
    s_target_diag.by_node[node - 1u]++;
    if (rc == AMR_ERR_BUSY) { s_target_diag.busy++; }
    else { s_target_diag.other++; }
    event->seq = s_target_diag.total;
    event->node = node;
    event->rc = rc;
    event->value = value;
    event->stamp = stamp;
    event->stamp_valid = s_diag_clock != NULL;
    event->deferred = deferred;
    amr_critical_exit();
}

amr_rc_t amr_canopen_send_target(uint8_t node, int32_t value)
{
    uint8_t        d[4];
    amr_rc_t       rc;

    if (!node_ok(node)) {
        return AMR_ERR_PARAM;
    }
    if ((s_bus == NULL) || (s_bus->send == NULL)) {
        return AMR_ERR_NOT_READY;
    }

    put_i32_le(d, value);

    amr_critical_enter();
    s_stats.target_tx++;
    amr_critical_exit();
    bool deferred = false;
    if (s_bus->send_result != NULL) {
        const amr_can_tx_result_t result = s_bus->send_result(AMR_CO_COB_RPDO3(node),d,4u);
        rc = result.rc == AMR_OK && result.submitted != 1u ? AMR_ERR_IO : result.rc;
        deferred = result.deferred;
    } else { rc = s_bus->send(AMR_CO_COB_RPDO3(node), d, 4u); }
    if (rc != AMR_OK) {
        target_failed(node, value, rc, deferred);
    }
    return rc;
}

amr_rc_t amr_canopen_send_target_pair(uint8_t node_a, int32_t value_a,
                                    uint8_t node_b, int32_t value_b)
{
    if (!node_ok(node_a) || !node_ok(node_b) || node_a == node_b) { return AMR_ERR_PARAM; }
    if (s_bus == NULL || s_bus->send == NULL) { return AMR_ERR_NOT_READY; }
    if (s_bus->send_pair == NULL) {
        const amr_rc_t first = amr_canopen_send_target(node_a, value_a);
        return first == AMR_OK ? amr_canopen_send_target(node_b, value_b) : first;
    }
    amr_can_frame_t frames[2] = {{0}};
    frames[0].id = AMR_CO_COB_RPDO3(node_a);
    frames[1].id = AMR_CO_COB_RPDO3(node_b);
    frames[0].dlc = frames[1].dlc = 4u;
    put_i32_le(frames[0].data, value_a);
    put_i32_le(frames[1].data, value_b);
    amr_critical_enter();
    s_stats.target_tx += 2u;
    amr_critical_exit();
    const amr_can_tx_result_t result = s_bus->send_pair(frames);
    const amr_rc_t rc = result.rc == AMR_OK && result.submitted != 3u ? AMR_ERR_IO : result.rc;
    if (rc != AMR_OK) {
        if (!(result.submitted & 1u)) { target_failed(node_a, value_a, rc, result.deferred); }
        if (!(result.submitted & 2u)) { target_failed(node_b, value_b, rc, result.deferred); }
    }
    return rc;
}

/* ------------------------------------------------------------------ */
/* SDO 客户端                                                          */
/* ------------------------------------------------------------------ */

static amr_rc_t sdo_send_request(uint8_t node, sdo_slot_t *s, amr_time_us_t now)
{
    uint8_t d[8];
    uint8_t cmd;

    (void)memset(d, 0, sizeof(d));

    if (s->is_write) {
        /* 加速下载的 ccs=1，n = 4 - 字节数（3/1/0 分别对应 4/2/1 字节） */
        cmd = (s->tx_size == 4u) ? 0x23u
            : ((s->tx_size == 2u) ? 0x2Bu : 0x2Fu);
        put_i32_le(&d[4], (int32_t)s->write_value);
    } else {
        cmd = 0x40u;   /* 加速上传请求 */
    }

    d[0] = cmd;
    d[1] = (uint8_t)(s->index & 0xFFu);         /* 索引低字节在前 */
    d[2] = (uint8_t)((s->index >> 8) & 0xFFu);
    d[3] = s->sub;

    amr_rc_t rc;
    s->send_deferred = false;
    if (s_bus->send_result != NULL) {
        const amr_can_tx_result_t result=s_bus->send_result(AMR_CO_COB_SDO_REQ(node),d,8u);
        rc=result.rc==AMR_OK && result.submitted!=1u ? AMR_ERR_IO : result.rc;
        s->send_deferred=result.deferred;
    } else { rc=s_bus->send(AMR_CO_COB_SDO_REQ(node),d,8u); }
    s->sent_at = now;
    if (rc==AMR_OK) { s_stats.sdo_started++; }
    return rc;
}

bool amr_canopen_sdo_deferred(uint8_t node)
{ return node_ok(node) && s_sdo[node].send_deferred; }

static amr_rc_t sdo_start(uint8_t node, bool is_write, uint16_t index, uint8_t sub,
                          uint32_t value, uint8_t size, amr_time_us_t now)
{
    sdo_slot_t *s;
    amr_rc_t    rc;

    if (!node_ok(node)) {
        return AMR_ERR_PARAM;
    }
    if (is_write && (size != 1u) && (size != 2u) && (size != 4u)) {
        /* >4 字节要走分段传输 —— 本车不需要，**明确拒绝而不是截断** */
        return AMR_ERR_PARAM;
    }
    if ((s_bus == NULL) || (s_bus->send == NULL)) {
        return AMR_ERR_NOT_READY;
    }

    s = &s_sdo[node];
    s->send_deferred = false;
    if (s->state == AMR_CO_SDO_BUSY) {
        return AMR_ERR_BUSY;
    }

    s->is_write    = is_write;
    s->index       = index;
    s->sub         = sub;
    s->tx_size     = size;
    s->write_value = value;
    s->read_value  = 0;
    s->read_size   = 0u;
    s->abort_code  = 0u;
    s->retry       = 0u;

    rc = sdo_send_request(node, s, now);
    if (rc != AMR_OK) {
        /* 帧没出去 ⇒ 不留"在途"假象，上层马上可以重排 */
        s->state = AMR_CO_SDO_IDLE;
        return rc;
    }

    s->state = AMR_CO_SDO_BUSY;
    return AMR_OK;
}

amr_rc_t amr_canopen_sdo_write_u32(uint8_t node, uint16_t index, uint8_t sub,
                                   uint32_t value, uint8_t size,
                                   amr_time_us_t now)
{
    return sdo_start(node, true, index, sub, value, size, now);
}

amr_rc_t amr_canopen_sdo_read_u32(uint8_t node, uint16_t index, uint8_t sub,
                                  amr_time_us_t now)
{
    return sdo_start(node, false, index, sub, 0u, 4u, now);
}

amr_canopen_sdo_state_t amr_canopen_sdo_state(uint8_t node)
{
    if (!node_ok(node)) {
        return AMR_CO_SDO_IDLE;
    }
    return s_sdo[node].state;
}

amr_rc_t amr_canopen_sdo_take_result(uint8_t node, int32_t *out_value,
                                     uint8_t *out_size, uint32_t *out_abort)
{
    sdo_slot_t *s;

    if (!node_ok(node)) {
        return AMR_ERR_PARAM;
    }

    s = &s_sdo[node];
    if ((s->state != AMR_CO_SDO_DONE) && (s->state != AMR_CO_SDO_ERROR)) {
        return AMR_ERR_STATE;      /* 无结果可取 */
    }

    if (out_value != NULL) {
        *out_value = s->is_write ? 0 : s->read_value;
    }
    if (out_size != NULL) {
        *out_size = s->is_write ? s->tx_size : s->read_size;
    }
    if (out_abort != NULL) {
        *out_abort = s->abort_code;
    }

    s->state = AMR_CO_SDO_IDLE;    /* 一次消费，之后回到可受理状态 */
    return AMR_OK;
}

static void sdo_on_response(uint8_t node, const amr_can_frame_t *f, amr_time_us_t now)
{
    sdo_slot_t *s = &s_sdo[node];
    uint8_t     cmd;
    uint16_t    idx;
    uint8_t     sub;

    (void)now;

    if (s->state != AMR_CO_SDO_BUSY) {
        /* 没有在途作业却收到响应：可能是上一轮的迟到响应（超时后重发过）。
           不计 unknown —— 它是**已知类型**的帧，只是没有对应作业。 */
        return;
    }
    if (f->dlc < 8u) {
        s->abort_code = AMR_CO_SDO_ABORT_BAD_FRAME;
        s->state      = AMR_CO_SDO_ERROR;
        s_stats.sdo_abort++;
        if (s_listener.on_sdo_done != NULL) {
            s_listener.on_sdo_done(node);
        }
        return;
    }

    cmd = f->data[0];
    idx = (uint16_t)((uint16_t)f->data[1] | ((uint16_t)f->data[2] << 8));
    sub = f->data[3];

    /* ⚠️ 索引/子索引必须与请求一致：不一致说明这是**别处的**响应
       （错的作业槽、或节点号配错），按它填结果比丢掉危险得多。 */
    if ((idx != s->index) || (sub != s->sub)) {
        return;                    /* 丢弃，等真正的响应或超时 */
    }

    if (cmd == 0x80u) {                                   /* 中止响应 */
        s->abort_code = (uint32_t)get_i32_le(&f->data[4]);
        s->state      = AMR_CO_SDO_ERROR;
        s_stats.sdo_abort++;
    } else if (cmd == 0x60u) {                            /* 写确认 */
        if (s->is_write) {
            s->state     = AMR_CO_SDO_DONE;
            s_stats.sdo_ok++;
        } else {
            s->abort_code = AMR_CO_SDO_ABORT_BAD_FRAME;   /* 读请求收到写确认 */
            s->state      = AMR_CO_SDO_ERROR;
            s_stats.sdo_abort++;
        }
    } else if ((cmd & 0xF0u) == 0x40u) {                  /* 读响应（加速上传） */
        if (s->is_write) {
            s->abort_code = AMR_CO_SDO_ABORT_BAD_FRAME;   /* 写请求收到读响应 */
            s->state      = AMR_CO_SDO_ERROR;
            s_stats.sdo_abort++;
        } else {
            /* n = 未使用字节数 ⇒ 有效字节数 = 4 - n（0x43→4 / 0x4B→2 / 0x4F→1） */
            const uint8_t n = (uint8_t)((cmd >> 2) & 0x03u);

            s->read_size = (uint8_t)(4u - n);
            s->read_value = get_i32_le(&f->data[4]);
            s->state     = AMR_CO_SDO_DONE;
            s_stats.sdo_ok++;
        }
    } else {
        s->abort_code = AMR_CO_SDO_ABORT_BAD_FRAME;
        s->state      = AMR_CO_SDO_ERROR;
        s_stats.sdo_abort++;
    }

    if (s_listener.on_sdo_done != NULL) {
        s_listener.on_sdo_done(node);
    }
}

/* ------------------------------------------------------------------ */
/* 上行路由                                                            */
/* ------------------------------------------------------------------ */

void amr_canopen_rx(const amr_can_frame_t *frame, amr_time_us_t now)
{
    uint8_t node;

    if (frame == NULL) {
        return;
    }

    node = amr_canopen_node_of_sdo_rsp(frame->id);
    if (node != 0u) {
        s_stats.rx_routed++;
        sdo_on_response(node, frame, now);
        return;
    }

    node = amr_canopen_node_of_tpdo2(frame->id);
    if (node != 0u) {
        /* TPDO2 的映射是"位置(4) + 速度(4)"（§6.3.1，读对象字典确证）。
           DLC 不足 8 ⇒ 不是本车配置的布局，**不猜**，按未识别计。 */
        if (frame->dlc < 8u) {
            s_stats.rx_unknown++;
            return;
        }
        {
            amr_canopen_feedback_t fb;

            fb.position_inc = get_i32_le(&frame->data[0]);
            fb.velocity     = get_i32_le(&frame->data[4]);
            s_stats.rx_routed++;
            if (s_listener.on_feedback != NULL) {
                s_listener.on_feedback(node, &fb, now);
            }
        }
        return;
    }

    node = amr_canopen_node_of_hb(frame->id);
    if (node != 0u) {
        if (frame->dlc < 1u) {
            s_stats.rx_unknown++;
            return;
        }
        s_stats.rx_routed++;
        if (s_listener.on_heartbeat != NULL) {
            s_listener.on_heartbeat(node, frame->data[0], now);
        }
        return;
    }

    node = amr_canopen_node_of_emcy(frame->id);
    if (node != 0u) {
        if (frame->dlc < 8u) {
            s_stats.rx_unknown++;
            return;
        }
        s_stats.rx_routed++;
        if (s_listener.on_emcy != NULL) {
            s_listener.on_emcy(node, frame->data, now);
        }
        return;
    }

    /* SYNC(0x080)、以及任何未映射的 ID。**计数但不处理** ——
       本车不依赖 SYNC（实测 TPDO2 事件驱动，台架无需 SYNC 即可收反馈）。 */
    s_stats.rx_unknown++;
}

void amr_canopen_update(amr_time_us_t now)
{
    uint8_t node;

    for (node = AMR_CO_NODE_MIN; node <= AMR_CO_NODE_MAX; node++) {
        sdo_slot_t *s = &s_sdo[node];

        if (s->state != AMR_CO_SDO_BUSY) {
            continue;
        }
        if (amr_time_diff(now, s->sent_at) < AMR_CO_SDO_TIMEOUT_US) {
            continue;
        }

        if (s->retry < AMR_CO_SDO_MAX_RETRY) {
            s->retry++;
            s_stats.sdo_retry++;
            /* 重发失败（邮箱满）不改变状态：下一个 update 再试，
               总有一次会走到超时上限 —— 不会无限期挂着。 */
            (void)sdo_send_request(node, s, now);
        } else {
            s->abort_code = AMR_CO_SDO_ABORT_TIMEOUT;
            s->state      = AMR_CO_SDO_ERROR;
            s_stats.sdo_timeout++;
            if (s_listener.on_sdo_done != NULL) {
                s_listener.on_sdo_done(node);
            }
        }
    }
}

/* ------------------------------------------------------------------ */
/* 生命周期与诊断                                                      */
/* ------------------------------------------------------------------ */

void amr_canopen_init(const amr_canopen_bus_ops_t *bus)
{
    (void)memset(s_sdo, 0, sizeof(s_sdo));
    (void)memset(&s_stats, 0, sizeof(s_stats));
    (void)memset(&s_target_diag, 0, sizeof(s_target_diag));
    s_diag_clock = NULL;
    s_bus = bus;
}

void amr_canopen_set_listener(const amr_canopen_listener_t *listener)
{
    if (listener == NULL) {
        (void)memset(&s_listener, 0, sizeof(s_listener));
    } else {
        s_listener = *listener;
    }
}

void amr_canopen_get_stats(amr_canopen_stats_t *out)
{
    if (out == NULL) {
        return;
    }
    *out = s_stats;
}

void amr_canopen_set_diag_clock(amr_time_us_t (*clock_now)(void))
{
    s_diag_clock = clock_now;
}

void amr_canopen_get_target_diag(amr_co_target_diag_t *out)
{
    if (out == NULL) { return; }
    amr_critical_enter();
    *out = s_target_diag;
    amr_critical_exit();
}
