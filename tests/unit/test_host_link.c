#include "host_link.h"
#include "cmd_snapshot.h"
#include "amr_test.h"

void test_host_link(void)
{
    amr_host_motion_t msg = {0};
    cmd_snapshot_t out;
    amr_host_link_stats_t stats;

    TEST_BEGIN("ROS command boundary: offline and replay are rejected");
    amr_host_link_init();
    msg.seq = 1u;
    msg.stamp_sec = 100;
    msg.valid_for_ms = 100u;
    msg.mode = 1u;
    msg.enable = true;
    msg.linear_mm_s = 100;
    TEST_EQ(amr_host_link_receive(&msg, 1000u, 100000000000LL), AMR_ERR_NOT_READY);
    amr_host_link_set_online(true);
    TEST_EQ(amr_host_link_receive(&msg, 1000u, 100000000000LL), AMR_OK);
    TEST_CHECK(cmd_snapshot_read_valid(&out, 100999u));
    TEST_EQ(out.chassis.linear, 100);
    TEST_CHECK(!cmd_snapshot_read_valid(&out, 101000u));
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 100000000000LL), AMR_ERR_PARAM);

    TEST_BEGIN("ROS command boundary: invalid TTL and ESTOP request are rejected");
    msg.seq = 2u;
    msg.valid_for_ms = 0u;
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 100000000000LL), AMR_ERR_PARAM);
    msg.valid_for_ms = 201u;
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 100000000000LL), AMR_ERR_PARAM);
    msg.valid_for_ms = 100u;
    msg.mode = 2u;
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 100000000000LL), AMR_ERR_PARAM);

    TEST_BEGIN("ROS command boundary: queued command keeps only remaining TTL");
    msg.mode = 1u;
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 100110000000LL), AMR_ERR_TIMEOUT);
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 99970000000LL), AMR_ERR_TIMEOUT);
    amr_host_link_get_stats(&stats);
    TEST_EQ(stats.last_reject_rc, AMR_ERR_TIMEOUT);
    TEST_EQ(stats.last_reject_at, 2000u);
    TEST_CHECK(stats.last_reject_epoch_ns == 99970000000LL);
    TEST_EQ(stats.last_reject_command.seq, 2u);
    msg.linear_mm_s = 99;
    amr_host_link_get_stats(&stats);
    TEST_EQ(stats.last_reject_command.linear_mm_s, 100); /* Owned copy. */
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 100010000000LL), AMR_OK);
    TEST_CHECK(cmd_snapshot_read_valid(&out, 91999u));
    TEST_CHECK(!cmd_snapshot_read_valid(&out, 92000u));

    TEST_BEGIN("ROS command boundary: disconnect invalidates immediately");
    amr_host_link_set_online(false);
    TEST_CHECK(!cmd_snapshot_read_valid(&out, 2001u));
    TEST_EQ(cmd_snapshot_last_rx_seq(), 0u); /* Disconnect starts a new tracking session. */
    amr_host_link_get_stats(&stats);
    TEST_EQ(stats.accepted, 2u);
    TEST_CHECK(!stats.agent_online);
    TEST_EQ(stats.last_reject_rc, AMR_ERR_TIMEOUT); /* Accept/offline retains evidence. */

    TEST_BEGIN("ROS command boundary: new Agent session and ESTOP latch");
    amr_host_link_set_online(true);
    msg.seq = 1u;
    TEST_EQ(amr_host_link_receive(&msg, 3000u, 100000000000LL), AMR_OK);
    cmd_snapshot_force_estop();
    amr_host_link_set_online(false);
    cmd_snapshot_read(&out);
    TEST_EQ(out.chassis.mode, CMD_MODE_ESTOP);
    amr_host_link_set_online(true);
    msg.seq = 1u;
    TEST_EQ(amr_host_link_receive(&msg, 4000u, 100000000000LL), AMR_ERR_FAULT);

    TEST_BEGIN("ROS command boundary: timer wrap cannot make TTL infinite");
    amr_host_link_init();
    amr_host_link_set_online(true);
    msg.seq = 1u;
    msg.valid_for_ms = 1u;
    TEST_EQ(amr_host_link_receive(&msg, UINT32_MAX - 999u,
                                  100000000000LL), AMR_OK);
    TEST_CHECK(cmd_snapshot_read_valid(&out, UINT32_MAX - 999u));
    TEST_CHECK(!cmd_snapshot_read_valid(&out, 1u));

    TEST_BEGIN("ROS command contract: STOP, disable, and enabled standstill");
    amr_host_link_init();
    amr_host_link_set_online(true);
    msg.seq = 1u;
    msg.mode = 0u;
    msg.enable = false;
    msg.linear_mm_s = 0;
    msg.angular_mrad_s = 0;
    TEST_EQ(amr_host_link_receive(&msg, 1000u, 100000000000LL), AMR_OK);
    msg.seq = 2u;
    msg.mode = 0u;
    msg.enable = true;
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 100000000000LL), AMR_ERR_PARAM);
    msg.seq = 2u;
    msg.mode = 1u;
    msg.enable = false;
    msg.linear_mm_s = 1;
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 100000000000LL), AMR_ERR_PARAM);
    msg.seq = 2u;
    msg.linear_mm_s = 0;
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 100000000000LL), AMR_OK);
    msg.seq = 3u;
    msg.enable = true;
    TEST_EQ(amr_host_link_receive(&msg, 3000u, 100000000000LL), AMR_OK);

    TEST_BEGIN("ROS command contract: sequence rollover skips reserved zero");
    amr_host_link_init();
    amr_host_link_set_online(true);
    msg.seq = UINT32_MAX;
    msg.mode = 1u;
    msg.enable = true;
    msg.valid_for_ms = 100u;
    TEST_EQ(amr_host_link_receive(&msg, 1000u, 100000000000LL), AMR_OK);
    msg.seq = 1u;
    TEST_EQ(amr_host_link_receive(&msg, 2000u, 100000000000LL), AMR_OK);

    TEST_BEGIN("ROS rejection diagnostic resets and handles NULL without dereference");
    amr_host_link_init();
    amr_host_link_get_stats(&stats);
    TEST_EQ(stats.last_reject_rc, AMR_OK);
    TEST_EQ(stats.rejected, 0u);
    TEST_EQ(amr_host_link_receive(NULL, 123u, 100000000000LL), AMR_ERR_PARAM);
    amr_host_link_get_stats(&stats);
    TEST_EQ(stats.rejected, 1u);
    TEST_EQ(stats.last_reject_command.seq, 0u);
    TEST_EQ(stats.last_reject_at, 123u);
}
