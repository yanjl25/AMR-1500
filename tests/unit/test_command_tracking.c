#include "amr_test.h"
#include "cmd_snapshot.h"
#include "host_link.h"
#include "motion_control.h"
#include "motor_device.h"
#include "chassis_control.h"
#include "cmd_arbiter.h"
#include "safety_supervisor.h"
#include "mechanism_control.h"
#include <string.h>

/* Exercise the production motion loop with controlled submission outcomes. */
static bool safe;
static amr_rc_t motor_rc[2], conversion_rc;
static unsigned calls;
static amr_motor_role_t last_role;
void amr_motor_stop_verified(uint32_t mask, amr_time_us_t now)
{ (void)mask; (void)now; }
bool amr_safety_motion_enabled(void) { return safe; }
bool amr_safety_bms_motion_allowed(void) { return true; } /* BMS tested by its real guard suite. */
bool amr_safety_dir_allowed(amr_move_dir_t direction) { (void)direction;return safe; }
void amr_arbiter_init(void) {}
void amr_arbiter_reset(void) {}
void amr_arbiter_apply(amr_time_us_t now, amr_mm_t *v, amr_mrad_t *w)
{ (void)now; (void)v; (void)w; }
amr_rc_t amr_chassis_twist_to_drive(const cmd_chassis_t *cmd, int32_t drive[2])
{ drive[0] = cmd->linear; drive[1] = cmd->linear; return conversion_rc; }
void amr_chassis_odom_update(const int32_t pos[2], amr_time_us_t now)
{ (void)pos; (void)now; }
void amr_chassis_odom_read(amr_chassis_odom_t *out) { memset(out, 0, sizeof(*out)); }
void amr_motor_read_status(amr_motor_role_t role, amr_motor_status_t *out)
{ (void)role; memset(out, 0, sizeof(*out)); }
amr_rc_t amr_motor_set_target(amr_motor_role_t role, int32_t value)
{ (void)value; calls++; last_role=role; return motor_rc[role == AMR_MOTOR_WALK_LEFT ? 0 : 1]; }
amr_rc_t amr_motor_set_walk_targets(const int32_t values[2])
{
    const amr_rc_t first = amr_motor_set_target(AMR_MOTOR_WALK_LEFT, values[0]);
    return first == AMR_OK ? amr_motor_set_target(AMR_MOTOR_WALK_RIGHT, values[1]) : first;
}

static void reset(void)
{
    cmd_snapshot_init(); amr_motion_init(); safe = true;
    motor_rc[0] = motor_rc[1] = conversion_rc = AMR_OK; calls = 0u;
}
static void write_cmd(uint32_t seq, amr_time_us_t now, bool stop)
{
    cmd_chassis_t c = {0};
    c.mode = stop ? CMD_MODE_STOP : CMD_MODE_VELOCITY;
    c.enable = !stop;
    TEST_EQ(cmd_snapshot_write_chassis(&c, seq, now, 200000u), AMR_OK);
}
static void expect(uint32_t rx, uint32_t exec)
{
    cmd_tracking_t t;
    cmd_snapshot_read_tracking(&t);
    TEST_CHECK(t.valid); TEST_EQ(t.last_rx_seq, rx); TEST_EQ(t.last_exec_seq, exec);
}
void test_command_tracking(void)
{
    cmd_snapshot_t old;
    reset(); expect(0u, 0u);
    TEST_BEGIN("Reception alone and safety rejection do not imply execution");
    write_cmd(10u, 1000u, false); expect(10u, 0u);
    safe = false; amr_motion_update(2000u); expect(10u, 0u);
    safe = true; amr_motion_update(3000u); expect(10u, 10u);
    TEST_EQ(calls, 3u); /* Safety entry now immediately submits one zero. */

    TEST_BEGIN("Partial submission, not ready and invalid geometry");
    write_cmd(11u, 4000u, false);
    motor_rc[1] = AMR_ERR_BUSY;
    amr_motion_update(5000u); expect(11u, 10u);
    motor_rc[0] = AMR_ERR_NOT_READY;
    amr_motion_update(6000u); expect(11u, 10u);
    motor_rc[0] = motor_rc[1] = AMR_OK;
    conversion_rc = AMR_ERR_PARAM;
    amr_motion_update(7000u); expect(11u, 10u);
    conversion_rc = AMR_OK;
    amr_motion_update(8000u); expect(11u, 11u);
    amr_motion_update(204000u); expect(11u, 11u);

    TEST_BEGIN("Stop requires successful zero submission for both wheels");
    reset(); write_cmd(20u, 100000u, true);
    amr_motion_update(100000u); expect(20u, 0u);
    amr_motion_update(200000u); expect(20u, 20u);
    reset(); write_cmd(21u, 100000u, true);
    motor_rc[0] = motor_rc[1] = AMR_ERR_BUSY;
    amr_motion_update(100000u); amr_motion_update(200000u); expect(21u, 0u);

    TEST_BEGIN("Disabled velocity and stop replacement retain separate evidence");
    reset(); write_cmd(22u, 100000u, true);
    amr_motion_update(100000u);
    write_cmd(23u, 150000u, true);
    amr_motion_update(200000u); expect(23u, 0u);
    amr_motion_update(300000u); expect(23u, 23u);
    reset(); write_cmd(24u, 100000u, true); cmd_snapshot_read(&old);
    old.chassis.mode = CMD_MODE_VELOCITY;
    TEST_EQ(cmd_snapshot_write_chassis(&old.chassis, 25u, 100000u, 200000u), AMR_OK);
    amr_motion_update(100000u); expect(25u, 0u);
    amr_motion_update(200000u); expect(25u, 25u);
    reset(); write_cmd(26u, 100000u, true);
    amr_motion_update(100000u);
    safe = false; amr_motion_update(150000u);
    safe = true; amr_motion_update(200000u); expect(26u, 0u);
    amr_motion_update(300000u); expect(26u, 0u); /* Expired before both submissions. */

    TEST_BEGIN("Expired, superseded, ESTOP and disconnected results are rejected");
    reset(); write_cmd(30u, 1000u, false); cmd_snapshot_read(&old);
    cmd_snapshot_mark_executed(&old, 201000u); expect(30u, 0u);
    write_cmd(31u, 2000u, false);
    cmd_snapshot_mark_executed(&old, 3000u); expect(31u, 0u);
    cmd_snapshot_read(&old); cmd_snapshot_force_estop();
    cmd_snapshot_mark_executed(&old, 3000u); expect(31u, 0u);
    cmd_snapshot_invalidate(); expect(0u, 0u);
    cmd_snapshot_mark_executed(&old, 3000u); expect(0u, 0u);
    TEST_EQ(cmd_snapshot_write_chassis(&old.chassis, 1u, 3000u, 100000u), AMR_ERR_FAULT);

    TEST_BEGIN("Sequence wrap and sender restart are session scoped");
    reset(); write_cmd(UINT32_MAX, 1000u, false);
    amr_motion_update(1000u); expect(UINT32_MAX, UINT32_MAX);
    cmd_snapshot_read(&old);
    write_cmd(1u, 2000u, false); amr_motion_update(2000u); expect(1u, 1u);
    cmd_snapshot_invalidate(); expect(0u, 0u);
    write_cmd(UINT32_MAX, 1000u, false);
    cmd_snapshot_mark_executed(&old, 1000u); expect(UINT32_MAX, 0u);
    amr_motion_update(1000u); expect(UINT32_MAX, UINT32_MAX);
    TEST_BEGIN("Control stop path retries the same BUSY wheel after 10ms, not 200ms");
    reset();motor_rc[0]=motor_rc[1]=AMR_ERR_BUSY;
    amr_motion_update(1000u);TEST_EQ(calls,1u);
    const amr_motor_role_t blocked_role=last_role;
    amr_motion_update(6000u);TEST_EQ(calls,1u);
    amr_motion_update(11000u);TEST_EQ(calls,2u);TEST_EQ(last_role,blocked_role);
    motor_rc[0]=motor_rc[1]=AMR_OK;
    amr_motion_update(16000u);TEST_EQ(calls,2u);
    amr_motion_update(21000u);TEST_EQ(calls,3u);TEST_EQ(last_role,blocked_role);
    amr_motion_update(121000u);TEST_EQ(calls,4u);TEST_CHECK(last_role!=blocked_role);
    TEST_BEGIN("Mechanism stop uses the same bounded retry and retains the failed axis");
    reset();amr_mech_init();motor_rc[0]=motor_rc[1]=AMR_ERR_BUSY;
    amr_mech_update(NULL,1000u);TEST_EQ(calls,1u);
    const amr_motor_role_t blocked_axis=last_role;
    amr_mech_update(NULL,6000u);TEST_EQ(calls,1u);
    amr_mech_update(NULL,11000u);TEST_EQ(calls,2u);TEST_EQ(last_role,blocked_axis);
    motor_rc[0]=motor_rc[1]=AMR_OK;
    amr_mech_update(NULL,21000u);TEST_EQ(calls,3u);TEST_EQ(last_role,blocked_axis);
    amr_mech_update(NULL,121000u);TEST_EQ(calls,4u);TEST_CHECK(last_role!=blocked_axis);
}
