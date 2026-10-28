/** 实车报文回放、TCP流拆帧、字段边界与异常路径。 */
#include "amr_test.h"
#include "bms_device.h"
#include "fixtures/bms_capture.h"
#include <string.h>

static void checksum(uint8_t *p, unsigned n)
{
    unsigned i, sum = 0u;
    p[3] = (uint8_t)n;
    for (i = 0u; i < n - 1u; ++i) { sum += p[i]; }
    p[n - 1u] = (uint8_t)(0u - sum);
}
static unsigned feed(bms_stream_t *s, const uint8_t *p, unsigned n, uint8_t *out, unsigned *len)
{
    unsigned i, count = 0u;
    for (i = 0u; i < n; ++i) {
        if (amr_bms_stream_feed(s, p[i], out, len)) { ++count; }
    }
    return count;
}
static unsigned full_frame(uint8_t *p, unsigned cells, unsigned ct, unsigned mt)
{
    unsigned i, pos = 5u;
    memset(p, 0, AMR_BMS_RSP_MAX);
    p[0] = 0x7Fu; p[1] = 0x10u; p[2] = 2u; p[4] = 0x12u;
    pos += 6u; p[pos++] = (uint8_t)cells;
    for (i = 0u; i < cells; ++i) { p[pos++] = 0xE4u; p[pos++] = 0x0Cu; } /* 3300 */
    for (i = 0u; i < (cells + 7u) / 8u; ++i) { p[pos++] = 0xFFu; }
    p[pos++] = (uint8_t)ct;
    for (i = 0u; i < ct; ++i) { p[pos++] = (uint8_t)(20u + i); }
    p[pos++] = (uint8_t)mt;
    for (i = 0u; i < mt; ++i) { p[pos++] = 26u; }
    p[pos++] = 2u; p[pos++] = 0u; /* cycles */
    p[pos++] = 0x73u; p[pos++] = 1u; /* remaining 371 */
    p[pos++] = 2u; p[pos++] = 2u; /* capacity 514 */
    p[pos++] = 0xC0u; ++pos;
    checksum(p, pos); return pos;
}

void test_bms_protocol(void)
{
    bms_mon_t mon; bms_full_t full; bms_aux_t aux;
    bms_stream_t stream;
    uint8_t frame[AMR_BMS_RSP_MAX], out[AMR_BMS_RSP_MAX], req[8];
    unsigned n, len, i, split;
    static const uint8_t error[] = {0x7F,0x10,0x02,0x06,0x00,0x69};
    static const uint8_t functions[] = {0x11,0x12,0x14,0x15,0x16,0x17,0x18,0x1C,0x20,0x21};

    TEST_BEGIN("BMS实车监控2：电流反号、51.4Ah、整数SOC与故障位");
    TEST_EQ(amr_bms_parse_mon2(capture_11, sizeof(capture_11), &mon), AMR_OK);
    TEST_CHECK(mon.valid && !mon.charging);
    TEST_EQ(mon.pack_mv, 49600); TEST_EQ(mon.pack_ma, 400);
    TEST_EQ(mon.cell_max_mv, 3309); TEST_EQ(mon.cell_min_mv, 3304);
    TEST_EQ(mon.temp_max, 24000); TEST_EQ(mon.temp_min, 24000);
    TEST_EQ(mon.remain_ah, 371); TEST_EQ(mon.capacity_ah, 514);
    TEST_EQ(mon.soc_permille, 721); TEST_EQ(mon.cycles, 2);
    TEST_EQ(mon.status[0], 16); TEST_EQ(mon.switch_state, 192);

    TEST_BEGIN("BMS实车监控3：15芯、2路电芯温度、1路MOS温度独立保留");
    TEST_EQ(amr_bms_parse_mon3(capture_12, sizeof(capture_12), &full), AMR_OK);
    TEST_CHECK(full.mon.valid && full.cell_temp_valid);
    TEST_EQ(full.cell_count, 15); TEST_EQ(full.cell_mv[0], 3305);
    TEST_EQ(full.cell_mv[14], 3307); TEST_EQ(full.mon.pack_mv, 49601);
    TEST_EQ(full.mon.pack_ma, 400); TEST_EQ(full.balance_bits, 0);
    TEST_EQ(full.cell_temp_count, 2); TEST_EQ(full.mos_temp_count, 1);
    TEST_EQ(full.cell_temp[0], 26000); TEST_EQ(full.cell_temp[1], 24000);
    TEST_EQ(full.mos_temp[0], 26000); TEST_EQ(full.mon.temp_max, 26000);
    TEST_EQ(full.mon.temp_min, 24000); TEST_EQ(full.mon.soc_permille, 721);

    TEST_BEGIN("BMS独立查询：实车状态、电流、电芯、温度、容量");
    TEST_EQ(amr_bms_parse_aux(capture_14, sizeof(capture_14), &aux), AMR_OK);
    TEST_EQ(aux.function, 0x14); TEST_EQ(aux.status[0], 16);
    TEST_EQ(amr_bms_parse_aux(capture_15, sizeof(capture_15), &aux), AMR_OK);
    TEST_EQ(aux.pack_ma, 400);
    TEST_EQ(amr_bms_parse_aux(capture_16, sizeof(capture_16), &aux), AMR_OK);
    TEST_EQ(aux.cell_count, 15); TEST_EQ(aux.cell_mv[14], 3307);
    TEST_EQ(amr_bms_parse_aux(capture_17, sizeof(capture_17), &aux), AMR_OK);
    TEST_EQ(aux.temp_count, 3); TEST_EQ(aux.temp[0], 26000); TEST_EQ(aux.temp[2], 24000);
    TEST_EQ(amr_bms_parse_aux(capture_18, sizeof(capture_18), &aux), AMR_OK);
    TEST_EQ(aux.capacity_ah, 514); TEST_EQ(aux.soc_permille, 721);
    TEST_EQ(amr_bms_parse_aux(capture_1C, sizeof(capture_1C), &aux), AMR_ERR_CRC);
    TEST_CHECK(!aux.valid); TEST_EQ(aux.switch_state, 0);
    TEST_EQ(amr_bms_parse_aux(capture_11, sizeof(capture_11), &aux), AMR_ERR_UNSUPPORTED);

    TEST_BEGIN("只读组帧白名单：校验、缓冲与写命令拒绝");
    for (i = 0u; i < sizeof(functions); ++i) {
        TEST_EQ(amr_bms_build_req(functions[i], req, 6u), 6);
        TEST_CHECK(amr_bms_verify(req, 6u)); TEST_EQ(req[4], functions[i]);
    }
    memset(req, 0xAA, sizeof(req));
    TEST_EQ(amr_bms_build_req(0x41, req, sizeof(req)), 0);
    TEST_EQ(amr_bms_build_req(0x30, req, sizeof(req)), 0);
    TEST_EQ(amr_bms_build_req(0x32, req, sizeof(req)), 0); TEST_EQ(req[0], 0xAA);
    TEST_EQ(amr_bms_build_req(0x11, req, 5u), 0);

    TEST_BEGIN("错误响应是6字节；帧长不允许uint8截断；错地址、版本和功能拒绝");
    TEST_CHECK(amr_bms_verify(error, sizeof(error)));
    TEST_EQ(amr_bms_parse_mon2(error, sizeof(error), &mon), AMR_ERR_FAULT);
    TEST_EQ(amr_bms_parse_mon3(error, sizeof(error), &full), AMR_ERR_FAULT);
    TEST_EQ(amr_bms_parse_aux(error, sizeof(error), &aux), AMR_ERR_FAULT);
    TEST_CHECK(!amr_bms_verify(capture_11, 283u)); /* 283截断为27，不能读越界 */
    for (i = 1u; i <= 2u; ++i) {
        memcpy(frame, capture_11, sizeof(capture_11)); frame[i] ^= 1u;
        checksum(frame, sizeof(capture_11));
        TEST_CHECK(!amr_bms_verify(frame, sizeof(capture_11)));
    }
    TEST_EQ(amr_bms_parse_mon2(capture_12, sizeof(capture_12), &mon), AMR_ERR_PARAM);
    TEST_EQ(amr_bms_parse_mon3(capture_11, sizeof(capture_11), &full), AMR_ERR_PARAM);
    TEST_EQ(amr_bms_parse_mon2(NULL, 0u, &mon), AMR_ERR_CRC);
    TEST_EQ(amr_bms_parse_mon3(NULL, 0u, NULL), AMR_ERR_PARAM);
    TEST_EQ(amr_bms_parse_aux(NULL, 0u, NULL), AMR_ERR_PARAM);

    TEST_BEGIN("容量零/剩余超总量拒绝；失败不保留部分数据");
    memcpy(frame, capture_11, sizeof(capture_11)); frame[23] = 0u; frame[24] = 0u;
    checksum(frame, sizeof(capture_11)); memset(&mon, 0xAA, sizeof(mon));
    TEST_EQ(amr_bms_parse_mon2(frame, sizeof(capture_11), &mon), AMR_ERR_RANGE);
    TEST_CHECK(!mon.valid); TEST_EQ(mon.pack_mv, 0); TEST_EQ(mon.status[0], 0);
    frame[23] = 1u; checksum(frame, sizeof(capture_11));
    TEST_EQ(amr_bms_parse_mon2(frame, sizeof(capture_11), &mon), AMR_ERR_RANGE);
    frame[21] = 0xFEu; frame[22] = 0xFFu; frame[23] = 0xFFu; frame[24] = 0xFFu;
    frame[9] = 0u; frame[10] = 0x80u; frame[17] = 127u; frame[18] = 128u;
    checksum(frame, sizeof(capture_11));
    TEST_EQ(amr_bms_parse_mon2(frame, sizeof(capture_11), &mon), AMR_OK);
    TEST_EQ(mon.pack_ma, 3276800); TEST_EQ(mon.soc_permille, 999);
    TEST_EQ(mon.temp_max, 127000); TEST_EQ(mon.temp_min, -128000);
    frame[9] = 0xFFu; frame[10] = 0x7Fu; checksum(frame, sizeof(capture_11));
    TEST_EQ(amr_bms_parse_mon2(frame, sizeof(capture_11), &mon), AMR_OK);
    TEST_EQ(mon.pack_ma, -3276700);

    TEST_BEGIN("动态数组：0/33芯拒绝；32芯及32+32温感、无温感、负温度");
    n = full_frame(frame, 32u, 32u, 32u);
    TEST_EQ(amr_bms_parse_mon3(frame, n, &full), AMR_OK);
    TEST_EQ(full.cell_count, 32); TEST_EQ(full.balance_bits, UINT32_MAX);
    TEST_EQ(full.mon.pack_mv, 105600); TEST_EQ(full.cell_temp[31], 51000);
    n = full_frame(frame, 15u, 0u, 0u);
    TEST_EQ(amr_bms_parse_mon3(frame, n, &full), AMR_OK);
    TEST_CHECK(!full.cell_temp_valid); TEST_EQ(full.mon.temp_max, 0);
    frame[11] = 0u; checksum(frame, n);
    TEST_EQ(amr_bms_parse_mon3(frame, n, &full), AMR_ERR_RANGE);
    frame[11] = 33u; checksum(frame, n);
    TEST_EQ(amr_bms_parse_mon3(frame, n, &full), AMR_ERR_RANGE);
    memcpy(frame, capture_12, sizeof(capture_12)); frame[44] = 33u;
    checksum(frame, sizeof(capture_12));
    TEST_EQ(amr_bms_parse_mon3(frame, sizeof(capture_12), &full), AMR_ERR_RANGE);
    memcpy(frame, capture_12, sizeof(capture_12)); frame[45] = 0xF6u;
    checksum(frame, sizeof(capture_12));
    TEST_EQ(amr_bms_parse_mon3(frame, sizeof(capture_12), &full), AMR_OK);
    TEST_EQ(full.cell_temp[0], -10000); TEST_EQ(full.mon.temp_min, -10000);

    TEST_BEGIN("有效校验但负载截断/多余字节拒绝，不越界");
    for (n = 6u; n < sizeof(capture_12); ++n) {
        memcpy(frame, capture_12, n); checksum(frame, n);
        TEST_CHECK(amr_bms_parse_mon3(frame, n, &full) != AMR_OK);
        TEST_CHECK(!full.mon.valid);
    }
    memcpy(frame, capture_12, sizeof(capture_12)); n = sizeof(capture_12) + 1u;
    frame[n - 2u] = 0u; checksum(frame, n);
    TEST_EQ(amr_bms_parse_mon3(frame, n, &full), AMR_ERR_PARAM);
    memcpy(frame, capture_17, sizeof(capture_17)); frame[5] = 33u; checksum(frame, sizeof(capture_17));
    TEST_EQ(amr_bms_parse_aux(frame, sizeof(capture_17), &aux), AMR_ERR_RANGE);

    TEST_BEGIN("TCP监控3任意切分边界：前半包不输出，后半包恰好一帧");
    for (split = 1u; split < sizeof(capture_12); ++split) {
        amr_bms_stream_reset(&stream);
        TEST_EQ(feed(&stream, capture_12, split, out, &len), 0);
        TEST_EQ(feed(&stream, capture_12 + split, sizeof(capture_12) - split, out, &len), 1);
        TEST_EQ(len, sizeof(capture_12)); TEST_CHECK(memcmp(out, capture_12, len) == 0);
    }
    TEST_BEGIN("粘包、噪声、坏校验及实车错帧后恢复同步");
    amr_bms_stream_reset(&stream);
    memset(frame, 0x7F, 20u); TEST_EQ(feed(&stream, frame, 20u, out, &len), 0);
    TEST_EQ(feed(&stream, capture_11, sizeof(capture_11), out, &len), 1);
    TEST_EQ(feed(&stream, capture_12, sizeof(capture_12), out, &len), 1);
    memcpy(frame, capture_11, sizeof(capture_11)); frame[26] ^= 1u;
    TEST_EQ(feed(&stream, frame, sizeof(capture_11), out, &len), 0);
    TEST_EQ(feed(&stream, capture_1C, sizeof(capture_1C), out, &len), 0);
    TEST_EQ(feed(&stream, capture_11, sizeof(capture_11), out, &len), 1);
    TEST_CHECK(stream.rejected_bytes > 0u);
    TEST_EQ(feed(&stream, error, sizeof(error), out, &len), 1);
    TEST_EQ(len, 6);

    TEST_BEGIN("255字节帧与含SOI的负载；超时清空半包后下一请求正常");
    memset(frame, 0x7F, sizeof(frame)); frame[0] = 0x7F; frame[1] = 0x10; frame[2] = 2;
    frame[4] = 0x20; checksum(frame, sizeof(frame));
    amr_bms_stream_reset(&stream);
    TEST_EQ(feed(&stream, frame, sizeof(frame), out, &len), 1); TEST_EQ(len, 255);
    TEST_CHECK(memcmp(frame, out, 255u) == 0);
    TEST_EQ(feed(&stream, capture_12, 10u, out, &len), 0);
    amr_bms_stream_reset(&stream); TEST_EQ(stream.used, 0);
    TEST_EQ(feed(&stream, capture_11, sizeof(capture_11), out, &len), 1);
    TEST_CHECK(!amr_bms_stream_feed(NULL, 0u, out, &len));
    amr_bms_stream_reset(NULL);
}
