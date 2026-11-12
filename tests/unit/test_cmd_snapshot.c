/**
 * @file    test_cmd_snapshot.c
 * @brief   命令快照的单测 —— 含一条关键安全规则。
 *
 * 被验证的安全规则：ESTOP 一旦锁存，**应用层不得用新命令把它顶掉**。
 * 这是「安全动作在前、上报在后」在数据层上的体现。
 */
#include "cmd_snapshot.h"
#include "amr_test.h"

void test_cmd_snapshot(void)
{
    cmd_snapshot_t out;
    cmd_chassis_t  c;

    /* ---------- 初值 ---------- */
    cmd_snapshot_init();

    TEST_BEGIN("init 后无有效命令");
    TEST_CHECK(!cmd_snapshot_read_valid(&out, 1000u));
    TEST_EQ(cmd_snapshot_last_rx_seq(), 0u);

    /* ---------- 入参校验 ---------- */
    c.linear  = 100;
    c.angular = -50;
    c.mode    = CMD_MODE_VELOCITY;
    c.enable  = true;

    TEST_BEGIN("入参校验");
    TEST_EQ(cmd_snapshot_write_chassis(NULL, 1u, 0u, 0u), AMR_ERR_PARAM);
    TEST_EQ(cmd_snapshot_write_chassis(&c, 0u, 0u, 0u), AMR_ERR_PARAM);  /* seq=0 被保留 */
    TEST_EQ(cmd_snapshot_write_chassis(&c, 1u, 0u, AMR_CMD_TTL_MAX_US + 1u),
            AMR_ERR_RANGE);
    /* 被拒绝的写入不得污染快照 */
    TEST_CHECK(!cmd_snapshot_read_valid(&out, 0u));

    /* ---------- 正常写入 ---------- */
    TEST_BEGIN("正常写入并可读回");
    TEST_EQ(cmd_snapshot_write_chassis(&c, 7u, 1000u, 100000u), AMR_OK);
    TEST_CHECK(cmd_snapshot_read_valid(&out, 1000u));
    TEST_EQ(out.chassis.linear, 100);
    TEST_EQ(out.chassis.angular, -50);
    TEST_EQ(out.chassis.mode, CMD_MODE_VELOCITY);
    TEST_CHECK(out.chassis.enable);
    TEST_EQ(out.rx_seq, 7u);
    TEST_EQ(out.validity.seq, 1u);
    TEST_EQ(out.validity.stamp, 1000u);
    TEST_EQ(cmd_snapshot_last_rx_seq(), 7u);

    TEST_BEGIN("seq 单调递增，回绕不落到 0");
    TEST_EQ(cmd_snapshot_write_chassis(&c, 8u, 1100u, 100000u), AMR_OK);
    cmd_snapshot_read(&out);
    TEST_EQ(out.validity.seq, 2u);

    /* ---------- 过期 ---------- */
    /* 注意时序：上面的「seq 单调递增」用例已经写过一次 (now=1100, ttl=100000)，
       valid_until 变成了 101100。这里重新写一条已知截止时刻的命令，
       免得测试依赖上一条用例留下的时间戳。 */
    TEST_BEGIN("命令到期（now=1000, ttl=100000 -> valid_until=101000）");
    TEST_EQ(cmd_snapshot_write_chassis(&c, 20u, 1000u, 100000u), AMR_OK);
    TEST_CHECK(cmd_snapshot_read_valid(&out, 100999u));
    TEST_CHECK(!cmd_snapshot_read_valid(&out, 101000u));   /* 到点即过期 */
    TEST_CHECK(!cmd_snapshot_read_valid(&out, 200000u));

    TEST_BEGIN("ttl=0 表示永不过期");
    TEST_EQ(cmd_snapshot_write_chassis(&c, 9u, 200000u, 0u), AMR_OK);
    TEST_CHECK(cmd_snapshot_read_valid(&out, 0xFFFFFFFFu));

    /* ---------- 安全规则：ESTOP 锁存 ---------- */
    TEST_BEGIN("ESTOP 锁存后应用层无法写回");
    cmd_snapshot_force_estop();

    cmd_snapshot_read(&out);
    TEST_EQ(out.chassis.mode, CMD_MODE_ESTOP);
    TEST_CHECK(!out.chassis.enable);
    TEST_EQ(out.chassis.linear, 0);
    TEST_EQ(out.chassis.angular, 0);

    /* 锁存期间任何新命令被拒绝 */
    TEST_EQ(cmd_snapshot_write_chassis(&c, 10u, 300000u, 100000u), AMR_ERR_FAULT);

    /* 且被拒绝后快照仍然是 ESTOP、仍然无效 */
    cmd_snapshot_read(&out);
    TEST_EQ(out.chassis.mode, CMD_MODE_ESTOP);
    TEST_CHECK(!out.chassis.enable);
    TEST_CHECK(!cmd_snapshot_read_valid(&out, 300000u));

    /* 连 ttl=0 的「永不过期」命令也不能解除 */
    TEST_EQ(cmd_snapshot_write_chassis(&c, 11u, 300000u, 0u), AMR_ERR_FAULT);

    /* ---------- 重新初始化后可恢复 ---------- */
    TEST_BEGIN("重新 init 可清除锁存（走显式复位流程）");
    cmd_snapshot_init();
    TEST_EQ(cmd_snapshot_write_chassis(&c, 12u, 400000u, 100000u), AMR_OK);
    TEST_CHECK(cmd_snapshot_read_valid(&out, 400000u));

    TEST_BEGIN("Zero local completion survives TTL; duplicates never extend deadline");
    cmd_snapshot_init();
    amr_time_us_t t=3000000;
    c=(cmd_chassis_t){.mode=CMD_MODE_VELOCITY,.enable=true};
    const amr_time_us_t stop_at=t;
    TEST_EQ(cmd_snapshot_write_received_chassis(&c,1,t,500000),AMR_OK);
    for(unsigned i=1;i<=375;i++){
        t+=5000;TEST_CHECK(cmd_snapshot_read_valid(&out,t));
        TEST_EQ(out.chassis.linear,0);TEST_EQ(out.chassis.angular,0);
    }
    TEST_EQ(t-stop_at,1875000u);
    TEST_EQ(cmd_snapshot_write_received_chassis(&c,2,stop_at+AMR_CMD_ZERO_STOP_MAX_US-1,500000),AMR_OK);
    TEST_CHECK(cmd_snapshot_read_valid(&out,stop_at+AMR_CMD_ZERO_STOP_MAX_US-1));
    TEST_CHECK(!cmd_snapshot_read_valid(&out,stop_at+AMR_CMD_ZERO_STOP_MAX_US));

    TEST_BEGIN("Zero completion is fenced by invalidation/ESTOP/new nonzero and handles wrap");
    const amr_time_us_t start=UINT32_MAX-100000;
    cmd_snapshot_init();
    TEST_EQ(cmd_snapshot_write_received_chassis(&c,1,start,500000),AMR_OK);
    TEST_CHECK(cmd_snapshot_read_valid(&out,start+2000000u));
    cmd_snapshot_invalidate();TEST_CHECK(!cmd_snapshot_read_valid(&out,start+2000001u));
    TEST_EQ(cmd_snapshot_write_received_chassis(&c,2,start,500000),AMR_OK);
    c.angular=100; /* linear zero alone must not protect a rotating command */
    TEST_EQ(cmd_snapshot_write_received_chassis(&c,3,start+1000u,500000),AMR_OK);
    TEST_CHECK(!cmd_snapshot_read_valid(&out,start+501000u));
    c.angular=0;
    TEST_EQ(cmd_snapshot_write_received_chassis(&c,4,1000,500000),AMR_OK);
    cmd_snapshot_force_estop();TEST_CHECK(!cmd_snapshot_read_valid(&out,600000));
    cmd_snapshot_init(); /* Leave no latch for subsequent suites. */
}
