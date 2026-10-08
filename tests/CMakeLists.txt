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
    unit/test_state_snapshot.c
    unit/test_watchdog.c
    unit/test_task_table.c
    unit/test_di_filter.c
    unit/test_safety_supervisor.c
    unit/test_safety_channel.c
    unit/test_log_service.c
)

add_executable(amr_tests ${AMR_TEST_SOURCES})

target_include_directories(amr_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(amr_tests PRIVATE amr_core)

if(MSVC)
    target_compile_options(amr_tests PRIVATE /W4)
else()
    target_compile_options(amr_tests PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()

add_test(NAME amr_unit COMMAND amr_tests)

# ---------------------------------------------------------------------------
# 把分层依赖检查也挂进 ctest —— 让架构禁令成为每次构建的一部分，
# 而不是写在文档里靠人自觉。
# ---------------------------------------------------------------------------
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_FOUND)
    add_test(NAME layering
             COMMAND ${Python3_EXECUTABLE}
                     ${CMAKE_CURRENT_SOURCE_DIR}/layering_check.py)
else()
    message(WARNING "未找到 Python3，跳过 layering 检查测试")
endif()
