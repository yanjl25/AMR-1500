/**
 * @file    test_state_snapshot.c
 * @brief   状态快照的单测 —— 重点验证「单写入者」的可观察行为。
 */
#include "state_snapshot.h"
#include "amr_test.h"

void test_state_snapshot(void)
{
    state_snapshot_t s;
    state_chassis_t  ch;
    state_bms_t      bms = {0};
    state_safety_t   sf;
    uint32_t         seq_before;

    state_snapshot_init();

    /* ---------- 初值 ---------- */
    TEST_BEGIN("init 默认值");
    state_snapshot_read(&s);
    TEST_EQ(s.fsm, FSM_INIT);
    TEST_EQ(s.chassis.left, 0);
    TEST_EQ(s.chassis.odom_yaw, 0);
    TEST_CHECK(!s.bms.online);
    TEST_CHECK(!s.safety.estop);
    TEST_EQ(s.last_rx_seq, 0u);
    TEST_EQ(s.last_exec_seq, 0u);
    TEST_CHECK(!amr_validity_ok(&s.validity, 1000u));  /* seq=0 -> 无效 */

    /* ---------- FSM ---------- */
    TEST_BEGIN("非法状态值被丢弃");
    state_snapshot_set_fsm(FSM_STATE_CNT);
    state_snapshot_read(&s);
    TEST_EQ(s.fsm, FSM_INIT);

    TEST_BEGIN("合法状态写入生效");
    state_snapshot_set_fsm(FSM_RUNNING);
    state_snapshot_read(&s);
    TEST_EQ(s.fsm, FSM_RUNNING);

    /* ---------- 底盘 ---------- */
    ch.left     = 120;
    ch.right    = -120;
    ch.odom_x   = 1000;
    ch.odom_y   = -500;
    ch.odom_yaw = 1571;
    state_snapshot_set_chassis(&ch);

    TEST_BEGIN("chassis 写入生效");
    state_snapshot_read(&s);
    TEST_EQ(s.chassis.left, 120);
    TEST_EQ(s.chassis.right, -120);
    TEST_EQ(s.chassis.odom_x, 1000);
    TEST_EQ(s.chassis.odom_y, -500);
    TEST_EQ(s.chassis.odom_yaw, 1571);

    /* ---------- NULL 保护 ---------- */
    TEST_BEGIN("NULL 入参不得写坏快照");
    state_snapshot_set_chassis(NULL);
    state_snapshot_set_bms(NULL);
    state_snapshot_set_safety(NULL);
    state_snapshot_read(&s);
    TEST_EQ(s.chassis.left, 120);      /* 保持原值 */
    TEST_EQ(s.chassis.odom_yaw, 1571);

    /* ---------- 各数据块互不干扰 ---------- */
    bms.pack_mv      = 25600;
    bms.pack_ma      = -3000;
    bms.soc_permille = 870u;
    bms.temp         = 31500;
    bms.charging     = true;
    bms.online       = true;
    state_snapshot_set_bms(&bms);

    sf.di_bits      = 0x0005u;
    sf.do_bits      = 0x0001u;
    sf.estop        = false;
    sf.bumper_front = true;
    sf.bumper_rear  = false;
    state_snapshot_set_safety(&sf);

    TEST_BEGIN("bms / safety 写入不影响 chassis");
    state_snapshot_read(&s);
    TEST_EQ(s.chassis.left, 120);
    TEST_EQ(s.bms.pack_mv, 25600);
    TEST_EQ(s.bms.pack_ma, -3000);
    TEST_EQ(s.bms.soc_permille, 870u);
    TEST_CHECK(s.bms.charging);
    TEST_EQ(s.safety.di_bits, 0x0005u);
    TEST_CHECK(s.safety.bumper_front);
    TEST_CHECK(!s.safety.bumper_rear);

    /* ---------- 命令序号单调性 ---------- */
    TEST_BEGIN("执行序号只增不减");
    state_snapshot_set_seq(10u, 5u);
    state_snapshot_read(&s);
    TEST_EQ(s.last_rx_seq, 10u);
    TEST_EQ(s.last_exec_seq, 5u);

    state_snapshot_set_seq(11u, 9u);
    state_snapshot_read(&s);
    TEST_EQ(s.last_rx_seq, 11u);
    TEST_EQ(s.last_exec_seq, 9u);

    /* 回退的执行序号必须被忽略，防止乱序/重放把进度写回去 */
    state_snapshot_set_seq(12u, 3u);
    state_snapshot_read(&s);
    TEST_EQ(s.last_rx_seq, 12u);
    TEST_EQ(s.last_exec_seq, 9u);

    /* ---------- 有效性刷新 ---------- */
    TEST_BEGIN("refresh 刷新有效性并递增 seq");
    state_snapshot_read(&s);
    seq_before = s.validity.seq;

    state_snapshot_refresh(5000u, 100000u);
    state_snapshot_read(&s);
    TEST_CHECK(amr_validity_ok(&s.validity, 5000u));
    TEST_EQ(s.validity.stamp, 5000u);
    TEST_EQ(s.validity.seq, seq_before + 1u);

    TEST_BEGIN("refresh 后到期");
    TEST_CHECK(amr_validity_ok(&s.validity, 104999u));
    TEST_CHECK(!amr_validity_ok(&s.validity, 105000u));
    TEST_BEGIN("独立里程计快照不覆盖速度、旧底盘块或BMS");
    state_snapshot_read(&s);
    const state_chassis_t old_chassis=s.chassis;
    const int32_t old_voltage=s.bms.pack_mv;
    state_drive_odometry_t pose={.x=123,.y=-456,.yaw=789,.sampled=true,.continuous=true,
                               .left_stamp=500,.right_stamp=600,.stamp=700};
    state_snapshot_set_odometry(&pose);state_snapshot_read(&s);
    TEST_EQ(s.odometry.x,123);TEST_EQ(s.odometry.y,-456);TEST_EQ(s.odometry.yaw,789);
    TEST_EQ(s.chassis.odom_x,old_chassis.odom_x);TEST_EQ(s.bms.pack_mv,old_voltage);
}
