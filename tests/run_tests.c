/**
 * @file    run_tests.c
 * @brief   PC 单测入口与框架实现。
 *
 * 跑法（不依赖任何硬件）：
 *     cmake -S . -B build/host -DAMR_TARGET=host
 *     cmake --build build/host
 *     ./build/host/amr_tests
 *
 * 退出码：0 = 全过，1 = 有失败。
 */
#include "amr_test.h"

int amr_test_checks = 0;
int amr_test_failures = 0;

void amr_test_begin(const char *name)
{
    printf("[CASE] %s\n", name);
}

void amr_test_check(int cond, const char *expr, const char *file, int line)
{
    amr_test_checks++;
    if (cond == 0) {
        amr_test_failures++;
        printf("   FAIL  %s:%d  %s\n", file, line, expr);
    }
}

void amr_test_eq_long(long got, long want, const char *expr,
                      const char *file, int line)
{
    amr_test_checks++;
    if (got != want) {
        amr_test_failures++;
        printf("   FAIL  %s:%d  %s\n         got %ld, want %ld\n",
               file, line, expr, got, want);
    }
}

/* 各测试套件（显式列出，不做自动注册 —— 免得靠链接器的行为） */
void test_validity(void);
void test_cmd_snapshot(void);
void test_command_tracking(void);
void test_host_link(void);
void test_state_snapshot(void);
void test_watchdog(void);
void test_task_table(void);
void test_safety_status(void);
void test_mechanism_status(void);
void test_drive_status(void);
void test_motor_velocity_poll(void);
void test_di_filter(void);
void test_safety_supervisor(void);
void test_safety_channel(void);
void test_log_service(void);
void test_chassis_control(void);
void test_canopen(void);
void test_can_tx_gate(void);
void test_motor_device(void);
void test_motion_control(void);
void test_cmd_arbiter(void);
void test_mechanism_control(void);
void test_bms_device(void);
void test_bms_protocol(void);
void test_bms_client(void);
void test_bms_status(void);
void test_dmx_device(void);
void test_light_status(void);
void test_light_command(void);
void test_bms_motion_guard(void);

int main(void)
{
    printf("=== AMR firmware host unit tests ===\n\n");

#if defined(AMR_TEST_BMS_GUARD_ONLY)
    test_bms_motion_guard();
#elif defined(AMR_TEST_COMMAND_TRACKING_ONLY)
    test_cmd_snapshot();
    test_host_link();
    test_command_tracking();
#elif defined(AMR_TEST_MOTOR_VELOCITY_ONLY)
    test_motor_velocity_poll();
#elif defined(AMR_TEST_DRIVE_STATUS_ONLY)
    test_drive_status();
#elif defined(AMR_TEST_MECHANISM_STATUS_ONLY)
    test_mechanism_status();
#elif defined(AMR_TEST_SAFETY_STATUS_ONLY)
    test_safety_status();
#elif defined(AMR_TEST_TASK_TABLE_ONLY)
    test_task_table();
#elif defined(AMR_TEST_LIGHT_ONLY)
    test_light_status();
    test_light_command();
    test_dmx_device();
#elif defined(AMR_TEST_BMS_ONLY)
    test_bms_device();
    test_bms_protocol();
    test_bms_client();
    test_bms_status();
#else
    test_validity();
    test_cmd_snapshot();
    test_host_link();
    test_state_snapshot();
    test_light_status();
    test_light_command();
    test_watchdog();
    test_task_table();
    test_di_filter();
    test_safety_supervisor();
    test_safety_channel();
    test_safety_status();
    test_log_service();
    test_mechanism_status();
    test_chassis_control();
    test_drive_status();
    test_canopen();
    test_can_tx_gate();
    test_motor_velocity_poll();
    test_motor_device();
    test_motion_control();
    test_cmd_arbiter();
    test_mechanism_control();
    test_bms_device();
    test_bms_protocol();
    test_dmx_device();
    test_bms_client();
    test_bms_status();
    test_bms_motion_guard();
#endif

    printf("\n=== %d checks, %d failures ===\n",
           amr_test_checks, amr_test_failures);

    if (amr_test_failures != 0) {
        printf("RESULT: FAIL\n");
        return 1;
    }

    printf("RESULT: PASS\n");
    return 0;
}
