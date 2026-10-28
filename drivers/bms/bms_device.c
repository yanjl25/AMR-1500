/** 百维 A5 协议：纯逻辑，无 HAL/RTOS/LwIP，无动态内存。 */
#include "bms_device.h"
#include <string.h>

static uint8_t cks_of(const uint8_t *p, unsigned n)
{
    unsigned sum = 0u, i;
    for (i = 0u; i < n; ++i) { sum += p[i]; }
    return (uint8_t)(0u - sum);
}

unsigned amr_bms_build_req(uint8_t fun, uint8_t out[], unsigned cap)
{
    if (out == NULL || cap < 6u) { return 0u; }
    switch (fun) {
    case AMR_BMS_FUN_MON2: case AMR_BMS_FUN_MON3:
    case AMR_BMS_FUN_STATE: case AMR_BMS_FUN_CURRENT:
    case AMR_BMS_FUN_CELLS: case AMR_BMS_FUN_TEMP:
    case AMR_BMS_FUN_CAPACITY: case AMR_BMS_FUN_SWITCH:
    case AMR_BMS_FUN_PRODUCT: case AMR_BMS_FUN_SERIAL: break;
    default: return 0u; /* 不提供写命令，也不默认轮询不可用的时间/历史。 */
    }
    out[0] = AMR_BMS_SOI; out[1] = AMR_BMS_ADD; out[2] = AMR_BMS_VER;
    out[3] = 6u; out[4] = fun; out[5] = cks_of(out, 5u);
    return 6u;
}

bool amr_bms_verify(const uint8_t *frame, unsigned len)
{
    if (frame == NULL || len < 6u || len > AMR_BMS_RSP_MAX) { return false; }
    return frame[0] == AMR_BMS_SOI && frame[1] == AMR_BMS_ADD &&
           frame[2] == AMR_BMS_VER && frame[3] == len &&
           frame[len - 1u] == cks_of(frame, len - 1u);
}

typedef struct { const uint8_t *p; unsigned pos, end; bool bad; } reader_t;

static uint8_t u8(reader_t *r)
{
    if (r->pos >= r->end) { r->bad = true; return 0u; }
    return r->p[r->pos++];
}
static uint16_t u16(reader_t *r)
{
    uint16_t lo = u8(r), hi = u8(r);
    return (uint16_t)(lo | (uint16_t)(hi << 8));
}
static int32_t signed16(uint16_t v)
{
    return v < 32768u ? (int32_t)v : (int32_t)v - 65536;
}
static amr_mdegc_t temperature(reader_t *r)
{
    uint8_t v = u8(r);
    return (v < 128u ? (int32_t)v : (int32_t)v - 256) * 1000;
}
static amr_rc_t begin(const uint8_t *p, unsigned len, reader_t *r)
{
    if (!amr_bms_verify(p, len)) { return AMR_ERR_CRC; }
    if (p[4] == 0u) { return len == 6u ? AMR_ERR_FAULT : AMR_ERR_PARAM; }
    r->p = p; r->pos = 5u; r->end = len - 1u; r->bad = false;
    return AMR_OK;
}
static bool complete(const reader_t *r) { return !r->bad && r->pos == r->end; }
static amr_rc_t soc(uint16_t remain, uint16_t cap, uint16_t *value)
{
    if (cap == 0u || remain > cap) { return AMR_ERR_RANGE; }
    *value = (uint16_t)((uint32_t)remain * 1000u / cap);
    return AMR_OK;
}
static void status(reader_t *r, uint8_t out[4])
{
    unsigned i;
    for (i = 0u; i < 4u; ++i) { out[i] = u8(r); }
}
static amr_rc_t read_cells(reader_t *r, uint8_t *count, uint16_t *values, uint32_t *balance)
{
    unsigned i, n;
    *count = u8(r);
    if (*count == 0u || *count > AMR_BMS_CELLS_MAX) { return AMR_ERR_RANGE; }
    for (i = 0u; i < *count; ++i) { values[i] = u16(r); }
    n = ((unsigned)*count + 7u) / 8u;
    *balance = 0u;
    for (i = 0u; i < n; ++i) { *balance |= (uint32_t)u8(r) << (i * 8u); }
    return r->bad ? AMR_ERR_PARAM : AMR_OK;
}
static amr_rc_t read_temps(reader_t *r, uint8_t *count, amr_mdegc_t *values)
{
    unsigned i;
    *count = u8(r);
    if (*count > AMR_BMS_TEMPS_MAX) { return AMR_ERR_RANGE; }
    for (i = 0u; i < *count; ++i) { values[i] = temperature(r); }
    return r->bad ? AMR_ERR_PARAM : AMR_OK;
}

amr_rc_t amr_bms_parse_mon2(const uint8_t *frame, unsigned len, bms_mon_t *out)
{
    bms_mon_t v = {0}; reader_t r; amr_rc_t rc;
    if (out == NULL) { return AMR_ERR_PARAM; }
    memset(out, 0, sizeof(*out));
    rc = begin(frame, len, &r);
    if (rc != AMR_OK) { return rc; }
    /* FUN/长度不符 ⇒ 入参非法。
       ⚠️ 别把"FUN==0"也塞进这里：FUN=0 的语义已在 `begin()` 里判掉了 ——
          **只有 6 字节的 `7F 10 02 06 00 CKS` 才是"错误应答"（FAULT）**，
          长度不对的 FUN=0 帧是结构异常（PARAM）。见 begin() 第 60 行。
          （tests/unit/test_bms_protocol.c 用实车抓包帧锁定这两条语义，
            改动前务必先跑 amr_bms_tests。） */
    if (frame[4] != AMR_BMS_FUN_MON2 || len != 27u) { return AMR_ERR_PARAM; }
    status(&r, v.status);
    v.pack_ma = -signed16(u16(&r)) * 100;
    v.cell_max_mv = u16(&r); v.cell_min_mv = u16(&r);
    v.pack_mv = (int32_t)u16(&r) * 10;
    v.temp_max = temperature(&r); v.temp_min = temperature(&r);
    v.cycles = u16(&r); v.remain_ah = u16(&r); v.capacity_ah = u16(&r);
    v.switch_state = u8(&r);
    if (!complete(&r)) { return AMR_ERR_PARAM; }
    if (v.cell_max_mv < v.cell_min_mv || v.temp_max < v.temp_min) { return AMR_ERR_RANGE; }
    rc = soc(v.remain_ah, v.capacity_ah, &v.soc_permille);
    if (rc != AMR_OK) { return rc; }
    /* 保护阈值不是解析有效域：高温/过压/欠压等合法测量必须到达上层。 */
    v.charging = (v.status[0] & 1u) != 0u; v.valid = true;
    *out = v; return AMR_OK;
}

amr_rc_t amr_bms_parse_mon3(const uint8_t *frame, unsigned len, bms_full_t *out)
{
    bms_full_t v = {0}; reader_t r; amr_rc_t rc; unsigned i;
    if (out == NULL) { return AMR_ERR_PARAM; }
    memset(out, 0, sizeof(*out));
    rc = begin(frame, len, &r);
    if (rc != AMR_OK) { return rc; }
    if (frame[4] != AMR_BMS_FUN_MON3) { return AMR_ERR_PARAM; }
    status(&r, v.mon.status); v.mon.pack_ma = -signed16(u16(&r)) * 100;
    rc = read_cells(&r, &v.cell_count, v.cell_mv, &v.balance_bits);
    if (rc != AMR_OK) { return rc; }
    rc = read_temps(&r, &v.cell_temp_count, v.cell_temp);
    if (rc != AMR_OK) { return rc; }
    rc = read_temps(&r, &v.mos_temp_count, v.mos_temp);
    if (rc != AMR_OK) { return rc; }
    v.mon.cycles = u16(&r); v.mon.remain_ah = u16(&r); v.mon.capacity_ah = u16(&r);
    v.mon.switch_state = u8(&r);
    if (!complete(&r)) { return AMR_ERR_PARAM; }
    rc = soc(v.mon.remain_ah, v.mon.capacity_ah, &v.mon.soc_permille);
    if (rc != AMR_OK) { return rc; }
    v.mon.cell_max_mv = v.mon.cell_min_mv = v.cell_mv[0];
    for (i = 0u; i < v.cell_count; ++i) {
        v.mon.pack_mv += v.cell_mv[i];
        if (v.cell_mv[i] > v.mon.cell_max_mv) { v.mon.cell_max_mv = v.cell_mv[i]; }
        if (v.cell_mv[i] < v.mon.cell_min_mv) { v.mon.cell_min_mv = v.cell_mv[i]; }
    }
    v.cell_temp_valid = v.cell_temp_count != 0u;
    if (v.cell_temp_valid) {
        v.mon.temp_max = v.mon.temp_min = v.cell_temp[0];
        for (i = 1u; i < v.cell_temp_count; ++i) {
            if (v.cell_temp[i] > v.mon.temp_max) { v.mon.temp_max = v.cell_temp[i]; }
            if (v.cell_temp[i] < v.mon.temp_min) { v.mon.temp_min = v.cell_temp[i]; }
        }
    }
    v.mon.charging = (v.mon.status[0] & 1u) != 0u; v.mon.valid = true;
    *out = v; return AMR_OK;
}

amr_rc_t amr_bms_parse_aux(const uint8_t *frame, unsigned len, bms_aux_t *out)
{
    bms_aux_t v = {0}; reader_t r; amr_rc_t rc;
    if (out == NULL) { return AMR_ERR_PARAM; }
    memset(out, 0, sizeof(*out));
    rc = begin(frame, len, &r);
    if (rc != AMR_OK) { return rc; }
    v.function = frame[4];
    switch (v.function) {
    case AMR_BMS_FUN_STATE: status(&r, v.status); break;
    case AMR_BMS_FUN_CURRENT: v.pack_ma = -signed16(u16(&r)) * 100; break;
    case AMR_BMS_FUN_CELLS:
        rc = read_cells(&r, &v.cell_count, v.cell_mv, &v.balance_bits); break;
    case AMR_BMS_FUN_TEMP: rc = read_temps(&r, &v.temp_count, v.temp); break;
    case AMR_BMS_FUN_CAPACITY:
        v.cycles = u16(&r); v.remain_ah = u16(&r); v.capacity_ah = u16(&r);
        if (r.bad) { return AMR_ERR_PARAM; }
        rc = soc(v.remain_ah, v.capacity_ah, &v.soc_permille); break;
    case AMR_BMS_FUN_SWITCH: v.switch_state = u8(&r); break;
    default: return AMR_ERR_UNSUPPORTED;
    }
    if (rc != AMR_OK) { return rc; }
    if (!complete(&r)) { return AMR_ERR_PARAM; }
    v.valid = true; *out = v; return AMR_OK;
}

void amr_bms_stream_reset(bms_stream_t *stream)
{
    if (stream != NULL) { memset(stream, 0, sizeof(*stream)); }
}
static void discard(bms_stream_t *s)
{
    --s->used;
    memmove(s->bytes, s->bytes + 1u, s->used);
    ++s->rejected_bytes;
}
bool amr_bms_stream_feed(bms_stream_t *s, uint8_t byte,
                         uint8_t frame[AMR_BMS_RSP_MAX], unsigned *len)
{
    unsigned n;
    if (len != NULL) { *len = 0u; }
    if (s == NULL || frame == NULL || len == NULL) { return false; }
    if (s->used >= AMR_BMS_RSP_MAX) { discard(s); }
    s->bytes[s->used++] = byte;
    while (s->used != 0u) {
        if (s->bytes[0] != AMR_BMS_SOI ||
            (s->used >= 2u && s->bytes[1] != AMR_BMS_ADD) ||
            (s->used >= 3u && s->bytes[2] != AMR_BMS_VER) ||
            (s->used >= 4u && s->bytes[3] < 6u)) { discard(s); continue; }
        if (s->used < 4u) { return false; }
        n = s->bytes[3];
        if (s->used < n) { return false; }
        if (!amr_bms_verify(s->bytes, n)) { discard(s); continue; }
        memcpy(frame, s->bytes, n); *len = n;
        s->used -= n; memmove(s->bytes, s->bytes + n, s->used);
        return true;
    }
    return false;
}
