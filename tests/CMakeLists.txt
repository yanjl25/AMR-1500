# ===========================================================================
# PC 单测 —— 不需要任何硬件
#
# 用宿主编译器（MSVC / MinGW / Clang 均可）编译 amr_core 的同一份源码，
# 只把临界区实现换成 tests/host/critical_host.c 的空实现。
# ===========================================================================

set(AMR_TEST_SOURCES
    run_tests.c
    host/critical_host.c
    unit/test_validity.c
    unit/test_cmd_snapshot.c
    unit/test_host_link.c
    unit/test_state_snapshot.c
    unit/test_watchdog.c
    unit/test_task_table.c
    unit/test_di_filter.c
    unit/test_safety_supervisor.c
    unit/test_safety_channel.c
    unit/test_safety_status.c
    unit/test_mechanism_status.c
    unit/test_drive_status.c
    unit/test_motor_velocity_poll.c
    unit/test_log_service.c
    unit/test_chassis_control.c
    unit/test_canopen.c
    unit/test_can_tx_gate.c
    unit/test_motor_device.c
    unit/test_motion_control.c
    unit/test_cmd_arbiter.c
    unit/test_mechanism_control.c
    unit/test_bms_device.c
    unit/test_bms_protocol.c
    unit/test_bms_client.c
    unit/test_bms_status.c
    unit/test_bms_motion_guard.c
    unit/test_dmx_device.c
    unit/test_light_status.c
    unit/test_light_command.c
)

add_executable(amr_service_wait_tests unit/test_microros_service_wait.c)
if(NOT MSVC)
    target_compile_options(amr_service_wait_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME microros_service_wait COMMAND amr_service_wait_tests)

add_executable(amr_tests ${AMR_TEST_SOURCES})

target_include_directories(amr_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_tests PRIVATE amr_core)

if(MSVC)
    target_compile_options(amr_tests PRIVATE /W4)
else()
    target_compile_options(amr_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()

add_test(NAME amr_unit COMMAND amr_tests)
add_executable(amr_ota_download_tests unit/test_ota_download.c)
target_link_libraries(amr_ota_download_tests PRIVATE amr_ota_core)
if(NOT MSVC)
    target_compile_options(amr_ota_download_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME ota_download COMMAND amr_ota_download_tests)
add_executable(amr_ota_worker_tests unit/test_ota_worker.c)
target_link_libraries(amr_ota_worker_tests PRIVATE amr_ota_core)
if(NOT MSVC)
    target_compile_options(amr_ota_worker_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME ota_worker COMMAND amr_ota_worker_tests)
add_executable(amr_ota_maintenance_tests unit/test_ota_maintenance.c)
target_link_libraries(amr_ota_maintenance_tests PRIVATE amr_ota_core)
if(NOT MSVC)
    target_compile_options(amr_ota_maintenance_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME ota_maintenance COMMAND amr_ota_maintenance_tests)
add_executable(amr_ota_stationary_tests unit/test_ota_stationary.c host/critical_host.c ../services/update/ota_stationary.c)
target_link_libraries(amr_ota_stationary_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_ota_stationary_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME ota_stationary COMMAND amr_ota_stationary_tests)
add_executable(amr_ota_protocol_peer host/ota_protocol_peer.c)
target_link_libraries(amr_ota_protocol_peer PRIVATE amr_ota_core)
if(NOT MSVC)
    target_compile_options(amr_ota_protocol_peer PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME ota_protocol COMMAND amr_ota_protocol_peer --self-test)
add_test(NAME ota_maintenance_protocol COMMAND amr_ota_protocol_peer --maintenance-self-test)
add_executable(amr_ota_cooperate_tests unit/test_ota_cooperate.c)
if(NOT MSVC)
    target_compile_options(amr_ota_cooperate_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME ota_cooperate COMMAND amr_ota_cooperate_tests)

# Compile the real board power/long-press owners with only HAL tick/IO/RTOS
# seams replaced. No hardware or relay operations occur in this executable.
add_executable(amr_bms_hold_nc_tests unit/test_bms_hold_nc.c
    ../app/bms_hold.c ../app/shutdown.c)
target_include_directories(amr_bms_hold_nc_tests PRIVATE
    host/power_hold ../app ../interfaces)
if(NOT MSVC)
    target_compile_options(amr_bms_hold_nc_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME bms_hold_nc COMMAND amr_bms_hold_nc_tests)

add_executable(amr_startup_supervisor_tests unit/test_startup_supervisor.c host/critical_host.c)
target_include_directories(amr_startup_supervisor_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../config)
target_link_libraries(amr_startup_supervisor_tests PRIVATE amr_core)
target_compile_definitions(amr_startup_supervisor_tests PRIVATE
    AMR_LIFT_ACTION_COMMISSION_BENCH=1 AMR_LIFT_EXTENDED_COMMISSION_BENCH=1
    AMR_LIFT_HEIGHT_MAP_BENCH=1 AMR_LIFT_HEIGHT_SPEED10_BENCH=1
    AMR_LIFT_LIMIT_REFERENCE_BENCH=1)
if(NOT MSVC)
    target_compile_options(amr_startup_supervisor_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME startup_supervisor COMMAND amr_startup_supervisor_tests)

# Current policy regression; historical SOC-stop scenarios remain archived offline.
add_executable(amr_startup_core_tests unit/test_startup_core.c)

target_link_libraries(amr_startup_core_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_startup_core_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME startup_supervisor_core COMMAND amr_startup_core_tests)

add_executable(amr_bms_guard_tests run_tests.c host/critical_host.c unit/test_bms_motion_guard.c)
target_include_directories(amr_bms_guard_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_bms_guard_tests PRIVATE amr_core)
target_compile_definitions(amr_bms_guard_tests PRIVATE AMR_TEST_BMS_GUARD_ONLY=1)
if(MSVC)
    target_compile_options(amr_bms_guard_tests PRIVATE /W4)
else()
    target_compile_options(amr_bms_guard_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME bms_motion_guard COMMAND amr_bms_guard_tests)

# BMS独立入口：板上电机调试期间仅运行协议测试，避免混入运动控制待复核项。
add_executable(amr_bms_tests run_tests.c host/critical_host.c
    unit/test_bms_device.c unit/test_bms_protocol.c unit/test_bms_client.c unit/test_bms_status.c)
target_include_directories(amr_bms_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_bms_tests PRIVATE amr_core)
target_compile_definitions(amr_bms_tests PRIVATE AMR_TEST_BMS_ONLY=1)
if(MSVC)
    target_compile_options(amr_bms_tests PRIVATE /W4)
else()
    target_compile_options(amr_bms_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME bms_protocol COMMAND amr_bms_tests)

# 灯带遥测独立验证，不运行运动控制测试。
add_executable(amr_light_tests run_tests.c host/critical_host.c
    unit/test_light_status.c unit/test_light_command.c unit/test_dmx_device.c)
target_include_directories(amr_light_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_light_tests PRIVATE amr_core)
target_compile_definitions(amr_light_tests PRIVATE AMR_TEST_LIGHT_ONLY=1)
if(MSVC)
    target_compile_options(amr_light_tests PRIVATE /W4)
else()
    target_compile_options(amr_light_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME light_status COMMAND amr_light_tests)

# 静态栈池预算独立验证，避免触发暂缓的运动控制套件。
add_executable(amr_task_table_tests run_tests.c unit/test_task_table.c)
target_include_directories(amr_task_table_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_task_table_tests PRIVATE amr_core)
target_compile_definitions(amr_task_table_tests PRIVATE AMR_TEST_TASK_TABLE_ONLY=1)
if(MSVC)
    target_compile_options(amr_task_table_tests PRIVATE /W4)
else()
    target_compile_options(amr_task_table_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME task_table COMMAND amr_task_table_tests)

add_executable(amr_safety_status_tests run_tests.c host/critical_host.c unit/test_safety_status.c)
target_include_directories(amr_safety_status_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_safety_status_tests PRIVATE amr_core)
target_compile_definitions(amr_safety_status_tests PRIVATE AMR_TEST_SAFETY_STATUS_ONLY=1)
if(MSVC)
    target_compile_options(amr_safety_status_tests PRIVATE /W4)
else()
    target_compile_options(amr_safety_status_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME safety_status COMMAND amr_safety_status_tests)

add_executable(amr_mechanism_status_tests run_tests.c host/critical_host.c unit/test_mechanism_status.c)
target_include_directories(amr_mechanism_status_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_mechanism_status_tests PRIVATE amr_core)
target_compile_definitions(amr_mechanism_status_tests PRIVATE AMR_TEST_MECHANISM_STATUS_ONLY=1)
if(MSVC)
    target_compile_options(amr_mechanism_status_tests PRIVATE /W4)
else()
    target_compile_options(amr_mechanism_status_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME mechanism_status COMMAND amr_mechanism_status_tests)

add_executable(amr_drive_status_tests run_tests.c host/critical_host.c unit/test_drive_status.c)
target_include_directories(amr_drive_status_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_drive_status_tests PRIVATE amr_core)
target_compile_definitions(amr_drive_status_tests PRIVATE AMR_TEST_DRIVE_STATUS_ONLY=1)
if(MSVC)
    target_compile_options(amr_drive_status_tests PRIVATE /W4)
else()
    target_compile_options(amr_drive_status_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME drive_status COMMAND amr_drive_status_tests)

add_executable(amr_motor_velocity_tests run_tests.c host/critical_host.c unit/test_motor_velocity_poll.c)
target_include_directories(amr_motor_velocity_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_motor_velocity_tests PRIVATE amr_core)
target_compile_definitions(amr_motor_velocity_tests PRIVATE AMR_TEST_MOTOR_VELOCITY_ONLY=1)
if(MSVC)
    target_compile_options(amr_motor_velocity_tests PRIVATE /W4)
else()
    target_compile_options(amr_motor_velocity_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME motor_velocity COMMAND amr_motor_velocity_tests)

add_executable(amr_command_tracking_tests run_tests.c host/critical_host.c
    unit/test_cmd_snapshot.c unit/test_host_link.c unit/test_command_tracking.c)
target_include_directories(amr_command_tracking_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_command_tracking_tests PRIVATE amr_core)
target_compile_definitions(amr_command_tracking_tests PRIVATE AMR_TEST_COMMAND_TRACKING_ONLY=1)
if(MSVC)
    target_compile_options(amr_command_tracking_tests PRIVATE /W4)
else()
    target_compile_options(amr_command_tracking_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME command_tracking COMMAND amr_command_tracking_tests)

# ---------------------------------------------------------------------------
# 把分层依赖检查也挂进 ctest —— 让架构禁令成为每次构建的一部分，
# 而不是写在文档里靠人自觉。
# ---------------------------------------------------------------------------
add_executable(amr_wheel_trace_tests unit/test_wheel_trace_standalone.c)
target_include_directories(amr_wheel_trace_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../interfaces)
if(NOT MSVC)
    target_compile_options(amr_wheel_trace_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME wheel_trace COMMAND amr_wheel_trace_tests)
add_executable(amr_stop_timing_tests unit/test_stop_timing.c)
target_include_directories(amr_stop_timing_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../interfaces)
if(NOT MSVC)
    target_compile_options(amr_stop_timing_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME stop_timing COMMAND amr_stop_timing_tests)
add_executable(amr_planar_odometry_tests unit/test_planar_odometry.c)
target_include_directories(amr_planar_odometry_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../interfaces)
if(NOT MSVC)
    target_compile_options(amr_planar_odometry_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
if(UNIX)
    target_link_libraries(amr_planar_odometry_tests PRIVATE m)
endif()
add_test(NAME planar_odometry COMMAND amr_planar_odometry_tests)
add_executable(amr_odom_gap_bench_tests unit/test_odom_gap_bench.c)
target_include_directories(amr_odom_gap_bench_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../interfaces)
if(NOT MSVC)
    target_compile_options(amr_odom_gap_bench_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME odom_gap_bench COMMAND amr_odom_gap_bench_tests)
add_executable(amr_mechanism_action_tests unit/test_mechanism_action.c)
target_link_libraries(amr_mechanism_action_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_mechanism_action_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME mechanism_action COMMAND amr_mechanism_action_tests)
add_executable(amr_lift_runtime_tests unit/test_lift_runtime.c host/critical_host.c)
target_link_libraries(amr_lift_runtime_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_runtime_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_runtime COMMAND amr_lift_runtime_tests)
add_executable(amr_lift_powered_hold_tests unit/test_lift_powered_hold.c)
target_link_libraries(amr_lift_powered_hold_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_powered_hold_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_powered_hold COMMAND amr_lift_powered_hold_tests)
add_executable(amr_lift_commission_tests unit/test_lift_commission.c host/critical_host.c)
target_link_libraries(amr_lift_commission_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_commission_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_commission COMMAND amr_lift_commission_tests)
add_executable(amr_lift_extended_commission_tests unit/test_lift_extended_commission.c host/critical_host.c)
target_link_libraries(amr_lift_extended_commission_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_extended_commission_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_extended_commission COMMAND amr_lift_extended_commission_tests)
add_executable(amr_lift_height_map_tests unit/test_lift_height_map.c host/critical_host.c)
target_link_libraries(amr_lift_height_map_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_height_map_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_height_map COMMAND amr_lift_height_map_tests)
add_executable(amr_lift_height_speed10_tests unit/test_lift_height_map.c host/critical_host.c)
target_compile_definitions(amr_lift_height_speed10_tests PRIVATE AMR_LIFT_HEIGHT_SPEED10_BENCH=1)
target_link_libraries(amr_lift_height_speed10_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_height_speed10_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_height_speed10 COMMAND amr_lift_height_speed10_tests)
add_executable(amr_lift_endpoint_tests unit/test_lift_endpoints.c host/critical_host.c)
target_compile_definitions(amr_lift_endpoint_tests PRIVATE AMR_LIFT_LIMIT_REFERENCE_BENCH=1 AMR_LIFT_HEIGHT_SPEED10_BENCH=1)
target_link_libraries(amr_lift_endpoint_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_endpoint_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_endpoints COMMAND amr_lift_endpoint_tests)
add_executable(amr_wheel_odom_message_tests unit/test_wheel_odom_message.c)
target_link_libraries(amr_wheel_odom_message_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_wheel_odom_message_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME wheel_odom_message COMMAND amr_wheel_odom_message_tests)
add_executable(amr_lift_jog_bench_tests unit/test_lift_jog_bench.c)
target_link_libraries(amr_lift_jog_bench_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_jog_bench_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_jog_bench COMMAND amr_lift_jog_bench_tests)
add_executable(amr_lift_lower_home_bench_tests unit/test_lift_lower_home_bench.c)
target_link_libraries(amr_lift_lower_home_bench_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_lower_home_bench_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_lower_home_bench COMMAND amr_lift_lower_home_bench_tests)
add_executable(amr_lift_action_link_tests unit/test_lift_action_link.c host/critical_host.c)
target_link_libraries(amr_lift_action_link_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_action_link_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_action_link COMMAND amr_lift_action_link_tests)
add_executable(amr_rotate_action_tests unit/test_rotate_action.c)
target_link_libraries(amr_rotate_action_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_rotate_action_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME rotate_action COMMAND amr_rotate_action_tests)
add_executable(amr_rotate_runtime_tests unit/test_rotate_runtime.c host/critical_host.c)
target_link_libraries(amr_rotate_runtime_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_rotate_runtime_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME rotate_runtime COMMAND amr_rotate_runtime_tests)
add_executable(amr_rotate_action_link_tests unit/test_rotate_action_link.c host/critical_host.c)
target_link_libraries(amr_rotate_action_link_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_rotate_action_link_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME rotate_action_link COMMAND amr_rotate_action_link_tests)

add_executable(amr_lift_autohome_tests unit/test_lift_autohome.c)
target_link_libraries(amr_lift_autohome_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_lift_autohome_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME lift_autohome COMMAND amr_lift_autohome_tests)

add_executable(amr_hal_timebase_tests platform/test_hal_timebase.c)
target_include_directories(amr_hal_timebase_tests PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/platform/hal_stub)
if(MSVC)
    target_compile_options(amr_hal_timebase_tests PRIVATE /W4)
else()
    target_compile_options(amr_hal_timebase_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME hal_timebase COMMAND amr_hal_timebase_tests)

# Host verification includes architecture and traceability gates. A missing
add_executable(amr_velocity_topics_tests unit/test_velocity_topics.c host/critical_host.c)
target_link_libraries(amr_velocity_topics_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_velocity_topics_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME velocity_topics COMMAND amr_velocity_topics_tests)
add_executable(amr_velocity_runtime_chain_tests unit/test_velocity_runtime_chain.c
    ../app/mechanism_topics.c host/critical_host.c)
target_include_directories(amr_velocity_runtime_chain_tests PRIVATE ../app ..)
target_compile_definitions(amr_velocity_runtime_chain_tests PRIVATE
    AMR_ENABLE_VELOCITY_TOPICS=1 AMR_ROTATE_MOTION_ENABLED=1 AMR_ROTATE_AUTO_HOME=0)
target_link_libraries(amr_velocity_runtime_chain_tests PRIVATE amr_core)
if(NOT MSVC)
    target_compile_options(amr_velocity_runtime_chain_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME velocity_runtime_chain COMMAND amr_velocity_runtime_chain_tests)
add_executable(amr_velocity_state_capture_tests unit/test_velocity_state_capture.c
    host/critical_host.c ../services/diagnostics/firmware_diagnostics.c)
target_include_directories(amr_velocity_state_capture_tests PRIVATE ../app ../interfaces)
if(NOT MSVC)
    target_compile_options(amr_velocity_state_capture_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME velocity_state_capture COMMAND amr_velocity_state_capture_tests)
foreach(test IN ITEMS mechanism_boot mechanism_velocity firmware_diagnostics)
    add_executable(amr_${test}_tests unit/test_${test}.c host/critical_host.c)
    target_link_libraries(amr_${test}_tests PRIVATE amr_core)
    if(NOT MSVC)
        target_compile_options(amr_${test}_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
    endif()
    add_test(NAME ${test} COMMAND amr_${test}_tests)
endforeach()

# Host verification includes architecture and traceability gates. A missing
# interpreter must fail configuration rather than silently omit these checks.
find_package(Python3 COMPONENTS Interpreter REQUIRED)
add_test(NAME tool_layout COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_tool_layout.py)
add_test(NAME storage_catalog COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_storage_catalog.py)
if(NOT MSVC)
    add_test(NAME ota_gate_capture COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_gate_capture.py ${CMAKE_C_COMPILER})
    add_test(NAME diag_dispatch COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test_diag_dispatch.py ${CMAKE_C_COMPILER})
    add_test(NAME ota_tcp_resources COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_tcp_resources.py ${CMAKE_C_COMPILER})
endif()
add_test(NAME ota_tcp_interop COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_tcp.py $<TARGET_FILE:amr_ota_protocol_peer>)
add_test(NAME ota_negative_matrix COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_negative_matrix.py --peer $<TARGET_FILE:amr_ota_protocol_peer>)
add_test(NAME ota_finish_capture COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_finish_capture.py)
add_test(NAME ota_query_check COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_query_check.py)
  add_test(NAME ota_flash_guard COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_flash.py)
add_executable(amr_ota_update_tests unit/test_ota_update.c)
target_link_libraries(amr_ota_update_tests PRIVATE amr_ota_core)
if(NOT MSVC)
    target_compile_options(amr_ota_update_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME ota_update_core COMMAND amr_ota_update_tests)
add_test(NAME ota_candidate_swd COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_candidate_swd.py $<TARGET_FILE:amr_ota_update_tests>)
add_test(NAME ota_trial_observe COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_trial_observe.py)
add_executable(amr_ota_trial_tests unit/test_ota_trial.c ../app/ota_trial_board.c host/critical_host.c)
target_include_directories(amr_ota_trial_tests PRIVATE host/ota_trial ../app ../platform)
target_link_libraries(amr_ota_trial_tests PRIVATE amr_ota_core amr_core)
if(NOT MSVC)
    target_compile_options(amr_ota_trial_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME ota_trial COMMAND amr_ota_trial_tests)
add_executable(amr_ota_migration_gate_tests unit/test_ota_trial.c ../app/ota_trial_board.c host/critical_host.c)
target_include_directories(amr_ota_migration_gate_tests PRIVATE host/ota_trial ../app ../platform)
target_compile_definitions(amr_ota_migration_gate_tests PRIVATE AMR_OTA_MIGRATION_READONLY=1)
target_link_libraries(amr_ota_migration_gate_tests PRIVATE amr_ota_core amr_core)
if(NOT MSVC)
    target_compile_options(amr_ota_migration_gate_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME ota_migration_gate COMMAND amr_ota_migration_gate_tests)
foreach(test IN ITEMS ota_boot ota_nor)
    add_executable(amr_${test}_tests unit/test_${test}.c)
    target_link_libraries(amr_${test}_tests PRIVATE amr_ota_core)
    if(NOT MSVC)
        target_compile_options(amr_${test}_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
    endif()
    add_test(NAME ${test} COMMAND amr_${test}_tests)
endforeach()
add_test(NAME ota_package COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_package.py $<TARGET_FILE:amr_ota_update_tests>)
if(NOT MSVC)
    add_test(NAME eth_transmit_timeout COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test_eth_transmit_timeout.py ${CMAKE_C_COMPILER})
endif()
add_test(NAME ota_migration_package COMMAND ${Python3_EXECUTABLE}
    ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_migration.py $<TARGET_FILE:amr_ota_update_tests>)
add_executable(amr_agent_link_monitor_tests unit/test_agent_link_monitor.c)
if(NOT MSVC)
    target_compile_options(amr_agent_link_monitor_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME agent_link_monitor COMMAND amr_agent_link_monitor_tests)
add_executable(amr_trace_history_tests unit/test_trace_history.c host/critical_host.c
    ../services/log/trace_history.c)
target_include_directories(amr_trace_history_tests PRIVATE ../interfaces)
target_compile_definitions(amr_trace_history_tests PRIVATE AMR_TRACE_TESTING=1)
if(NOT MSVC)
  target_compile_options(amr_trace_history_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME trace_history COMMAND amr_trace_history_tests)
add_test(NAME history_storage COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_history_storage.py)
add_test(NAME history_engine COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_history_engine.py)
add_test(NAME history_interop COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_history_interop.py $<TARGET_FILE:amr_trace_history_tests>)
add_test(NAME history_host COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test_history_host.py)
add_executable(amr_startup_light_tests unit/test_startup_light.c host/critical_host.c)
target_link_libraries(amr_startup_light_tests PRIVATE amr_core)
add_test(NAME startup_light COMMAND amr_startup_light_tests)
add_executable(amr_function_demo_config_tests unit/test_function_demo_config.c)
target_include_directories(amr_function_demo_config_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../interfaces)
target_compile_definitions(amr_function_demo_config_tests PRIVATE
    AMR_LIFT_ACTION_COMMISSION_BENCH=1 AMR_LIFT_EXTENDED_COMMISSION_BENCH=1
    AMR_LIFT_HEIGHT_MAP_BENCH=1 AMR_LIFT_HEIGHT_SPEED10_BENCH=1
    AMR_LIFT_LIMIT_REFERENCE_BENCH=1 AMR_ROTATE_MOTION_ENABLED=1)
add_test(NAME function_demo_config COMMAND amr_function_demo_config_tests)
add_executable(amr_rk_integration_config_tests unit/test_rk_integration_config.c
    unit/rk_lift_reference.c ../control/chassis/chassis_control.c)
target_include_directories(amr_rk_integration_config_tests PRIVATE ../interfaces)
target_compile_definitions(amr_rk_integration_config_tests PRIVATE AMR_RK_INTEGRATION=1
    AMR_ROTATE_MOTION_ENABLED=1 AMR_ROTATE_AUTO_HOME=0 AMR_STARTUP_READONLY=0
    AMR_CHASSIS_MAX_LINEAR_MM_S=100 AMR_CHASSIS_MAX_ANGULAR_MRAD_S=200)
if(NOT MSVC)
    target_compile_options(amr_rk_integration_config_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
add_test(NAME rk_integration_config COMMAND amr_rk_integration_config_tests)
add_executable(amr_raised_speed_profile_tests unit/test_raised_speed_profile.c
    ../control/chassis/chassis_control.c ../services/host_link/velocity_topics.c host/critical_host.c)
target_include_directories(amr_raised_speed_profile_tests PRIVATE ../interfaces)
target_compile_definitions(amr_raised_speed_profile_tests PRIVATE AMR_RAISED_SPEED_TEST=1
    AMR_CHASSIS_MAX_LINEAR_MM_S=1000 AMR_CHASSIS_MAX_ANGULAR_MRAD_S=200)
target_link_libraries(amr_raised_speed_profile_tests PRIVATE amr_core)
add_test(NAME raised_speed_profile COMMAND amr_raised_speed_profile_tests)
add_executable(amr_rk_speed_limits_tests unit/test_rk_speed_limits.c
    ../control/chassis/chassis_control.c ../services/host_link/velocity_topics.c host/critical_host.c)
target_include_directories(amr_rk_speed_limits_tests PRIVATE ../interfaces)
target_compile_definitions(amr_rk_speed_limits_tests PRIVATE AMR_RK_INTEGRATION=1
    AMR_CHASSIS_MAX_LINEAR_MM_S=2000 AMR_CHASSIS_MAX_ANGULAR_MRAD_S=500
    AMR_LIFT_MAX_SPEED_UM_S=20000 AMR_ROTATE_MAX_SPEED_UDEG_S=180000000)
target_link_libraries(amr_rk_speed_limits_tests PRIVATE amr_core)
add_test(NAME rk_speed_limits COMMAND amr_rk_speed_limits_tests)
foreach(mode IN ITEMS legacy demo rk)
    add_executable(amr_host_gate_${mode}_tests unit/test_host_command_gate.c)
    target_compile_definitions(amr_host_gate_${mode}_tests PRIVATE AMR_ENABLE_ROTATE_ACTION=1)
    if(mode STREQUAL legacy)
        target_compile_definitions(amr_host_gate_${mode}_tests PRIVATE EXPECTED_GATE=0)
    elseif(mode STREQUAL demo)
        target_compile_definitions(amr_host_gate_${mode}_tests PRIVATE AMR_FUNCTION_DEMO=1 EXPECTED_GATE=1)
    else()
        target_compile_definitions(amr_host_gate_${mode}_tests PRIVATE AMR_RK_INTEGRATION=1 EXPECTED_GATE=1)
    endif()
    add_test(NAME host_gate_${mode} COMMAND amr_host_gate_${mode}_tests)
endforeach()
if(Python3_FOUND)
    add_test(NAME ota_metadata_install COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test_ota_metadata_install.py)
    add_test(NAME velocity_test_guard COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test_amr_velocity_test.py)
    add_test(NAME debug_monitor_guard COMMAND ${Python3_EXECUTABLE}
        ${CMAKE_CURRENT_SOURCE_DIR}/test_amr_debug_monitor.py)
    add_test(NAME function_demo_plan COMMAND ${Python3_EXECUTABLE}
             ${CMAKE_CURRENT_SOURCE_DIR}/test_amr_function_demo.py)
    add_test(NAME lift_action_guard
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_lift_action_guard.py)
    add_test(NAME traceability
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/../tools/traceability_check.py)
    add_test(NAME traceability_negative
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_traceability_check.py)
    add_test(NAME raised_stop_settle
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_raised_stop_settle.py)
    add_test(NAME wheel_trace_decode
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_wheel_trace_read.py)
    add_test(NAME lift_audit_decode
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_lift_drive_audit_read.py)
    add_test(NAME rotate_audit_decode
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_rotate_drive_audit_read.py)
    add_test(NAME rotate_startup_guard
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_rotate_startup_guard.py)
    add_test(NAME lift_jog_controller
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/test_lift_jog_controller.py)
    add_test(NAME layering
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/layering_check.py)
else()
    message(WARNING "未找到 Python3，跳过 layering 检查测试")
endif()
