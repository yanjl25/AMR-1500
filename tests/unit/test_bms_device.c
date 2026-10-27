/**
 * @file    test_bms_device.c
 * @brief   L2 bms_device 协议模块单测 —— 组帧 / 校验 / 解析。
 *
 * 请求帧取自《BMS 串口通信协议 A5》§6.2.4；合成应答使用15串电池数值。
 * 保护阈值由上层判定，协议层保留合法的高温、过压等故障读数。
 */
#include "amr_test.h"
#include "bms_device.h"

static uint8_t s_frame[27];

/** 改动字段后重算 CKS（保持帧仍合法，便于单独测某一字段）。 */
static void re_cks(void)
{
    unsigned sum = 0u;
    unsigned i;
    for (i = 0u; i < 26u; i++) {
        sum += s_frame[i];
    }
    s_frame[26] = (uint8_t)(0 - sum);
}

/** 载入一条**本电池（磷酸铁锂 15 串）合理域内**的 0x11 应答帧。 */
static void make_frame(void)
{
    s_frame[0]  = 0x7F;
    s_frame[1]  = 0x10;
    s_frame[2]  = 0x02;
    s_frame[3]  = 0x1B;                 /* LEN = 27 */
    s_frame[4]  = 0x11;                 /* FUN = 监控2 */
    s_frame[5]  = 0x01;                 /* 状态 Bit0 充电 */
    s_frame[6]  = 0x00;
    s_frame[7]  = 0x00;
    s_frame[8]  = 0x00;
    s_frame[9]  = 0x14;                 /* 电流 20 = +2.0A（充电正） */
    s_frame[10] = 0x00;
    s_frame[11] = 0x48;                 /* 最高单体 0x0D48 = 3400 mV */
    s_frame[12] = 0x0D;
    s_frame[13] = 0x16;                 /* 最低单体 0x0D16 = 3350 mV */
    s_frame[14] = 0x0D;
    s_frame[15] = 0xEC;                 /* 总压 0x13EC = 5100 → 51.0V */
    s_frame[16] = 0x13;
    s_frame[17] = 0x1E;                 /* 最高温 30℃ */
    s_frame[18] = 0x1E;                 /* 最低温 30℃ */
    s_frame[19] = 0x00;                 /* 循环 0 */
    s_frame[20] = 0x00;
    s_frame[21] = 0xC2;                 /* 剩余 0x01C2 = 450 = 45.0AH */
    s_frame[22] = 0x01;
    s_frame[23] = 0xF4;                 /* 容量 0x01F4 = 500 = 50.0AH */
    s_frame[24] = 0x01;
    s_frame[25] = 0xC0;                 /* 开关：充放都导通 */
    re_cks();
}

void test_bms_device(void)
{
    bms_mon_t m;
    uint8_t   buf[8];

    /* ---------- 组帧 ---------- */
    TEST_BEGIN("组帧：0x11 请求 = SOI/ADD/VER/LEN/FUN/CKS，与手册逐字节一致");
    TEST_EQ(amr_bms_build_req(AMR_BMS_FUN_MON2, buf, sizeof(buf)), 6);
    TEST_EQ(buf[0], 0x7F);
    TEST_EQ(buf[1], 0x10);
    TEST_EQ(buf[2], 0x02);
    TEST_EQ(buf[3], 0x06);
    TEST_EQ(buf[4], 0x11);
    TEST_EQ(buf[5], 0x58);                      /* 手册示例 CKS = 0x58 */

    TEST_BEGIN("组帧：不支持的功能码 / 缓冲不足 一律返回 0，不写坏缓冲");
    TEST_EQ(amr_bms_build_req(0x41u, buf, sizeof(buf)), 0);  /* 带参指令不走通用路径 */
    TEST_EQ(amr_bms_build_req(AMR_BMS_FUN_MON2, buf, 5u), 0); /* 缓冲不足 */
    TEST_EQ(amr_bms_build_req(AMR_BMS_FUN_MON2, NULL, 8u), 0);

    /* ---------- 校验 ---------- */
    TEST_BEGIN("校验：合法帧通过，CKS/长度/头 任一错误都拒");
    make_frame();
    TEST_CHECK(amr_bms_verify(s_frame, 27));
    s_frame[26] ^= 0xFFu;                       /* 破坏 CKS */
    TEST_CHECK(!amr_bms_verify(s_frame, 27));
    make_frame();
    s_frame[3] = 26u;                           /* LEN 与实际长度不符 */
    TEST_CHECK(!amr_bms_verify(s_frame, 27));
    make_frame();
    s_frame[0] = 0x00u;                         /* SOI 错 */
    TEST_CHECK(!amr_bms_verify(s_frame, 27));

    /* ---------- 解析（示例帧） ---------- */
    TEST_BEGIN("解析：单位换算与符号逐字段核对");
    make_frame();
    TEST_EQ(amr_bms_parse_mon2(s_frame, 27, &m), AMR_OK);
    TEST_CHECK(m.valid);
    TEST_EQ(m.pack_mv, 51000);                  /* 51.0V */
    TEST_EQ(m.pack_ma, -2000);                  /* 2.0A 充电 → -2.0A 放电方向 */
    TEST_EQ(m.temp_max, 30000);                 /* 30℃ */
    TEST_EQ(m.temp_min, 30000);
    TEST_EQ(m.cycles, 0);
    TEST_EQ(m.remain_ah, 450);
    TEST_EQ(m.capacity_ah, 500);
    TEST_EQ(m.soc_permille, 900);               /* 45/50 = 90.0% */
    TEST_CHECK(m.charging);
    TEST_EQ(m.switch_state, 0xC0);

    TEST_BEGIN("解析：放电帧——电流为负值，反号后 pack_ma 为正（放电）");
    make_frame();
    s_frame[9]  = 0xEC;                         /* -20 = -2.0A（放电） */
    s_frame[10] = 0xFF;
    s_frame[5]  = 0x10;                         /* Bit0 清零、Bit4 放电标志置位 */
    re_cks();
    TEST_EQ(amr_bms_parse_mon2(s_frame, 27, &m), AMR_OK);
    TEST_EQ(m.pack_ma, 2000);                   /* 放电 2.0A → +2.0A */
    TEST_CHECK(!m.charging);

    /* ---------- 错误路径 ---------- */
    TEST_BEGIN("解析：CKS 错 → AMR_ERR_CRC");
    make_frame();
    s_frame[26] ^= 0xFFu;
    TEST_EQ(amr_bms_parse_mon2(s_frame, 27, &m), AMR_ERR_CRC);

    TEST_BEGIN("解析：错误应答（FUN=0x00）→ AMR_ERR_FAULT");
    {
        const uint8_t error[] = {0x7F, 0x10, 0x02, 0x06, 0x00, 0x69};
        TEST_EQ(amr_bms_parse_mon2(error, sizeof(error), &m), AMR_ERR_FAULT);
    }

    TEST_BEGIN("解析：合法高温必须传给上层保护判断");
    make_frame();
    s_frame[17] = 100;                          /* 最高温度 100℃ 越界 */
    re_cks();
    TEST_EQ(amr_bms_parse_mon2(s_frame, 27, &m), AMR_OK);
    TEST_EQ(m.temp_max, 100000);

    TEST_BEGIN("解析：合法过压必须传给上层保护判断");
    make_frame();
    s_frame[15] = 0x64;                         /* 总压 0x1564 = 5476 → 54.76V */
    s_frame[16] = 0x15;
    re_cks();
    TEST_EQ(amr_bms_parse_mon2(s_frame, 27, &m), AMR_OK);
    TEST_EQ(m.pack_mv, 54760);

    TEST_BEGIN("解析：FUN 不是 0x11 → AMR_ERR_PARAM");
    make_frame();
    s_frame[4] = 0x12u;                         /* 监控3 不是本函数职责 */
    re_cks();
    TEST_EQ(amr_bms_parse_mon2(s_frame, 27, &m), AMR_ERR_PARAM);
}
