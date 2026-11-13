cmake_minimum_required(VERSION 3.20)
project(amr_firmware LANGUAGES C ASM)

# ===========================================================================
# 目标选择
#   host   : PC 单测。不需要任何硬件，L3~L5 的纯逻辑在这里验证。
#   target : STM32F407ZET6 固件，产出 .elf / .hex / .bin。
#
# 本仓库的根目录**就是**固件工程目录（固件独立成仓）。
# 以下命令一律在**仓库根**执行：
#
#   host:
#     cmake -S . -B build/host -G Ninja -DAMR_TARGET=host -DCMAKE_C_COMPILER=gcc
#     cmake --build build/host && ctest --test-dir build/host --output-on-failure
#
#   target:
#     cmake -S . -B build/target -G Ninja -DAMR_TARGET=target \
#           "-DCMAKE_TOOLCHAIN_FILE=<本仓库绝对路径>/cmake/arm-none-eabi.cmake"
#     cmake --build build/target
#
#     ⚠️ 工具链文件必须用**绝对路径**，且整个 -D 参数要加引号。
#        CMake 会把 CMAKE_TOOLCHAIN_FILE 的相对路径按**构建目录**解析，
#        写成 cmake/arm-none-eabi.cmake 会导致工具链文件根本没被加载、
#        编译器判为空。更麻烦的是报错信息指向 CMakeDetermineSystem 并抱怨
#        找不到 Ninja，与真实原因完全无关 —— 这个坑实测踩过。
#        （PowerShell 还会把 .cmake 当独立参数吃掉，所以引号同样不能省。）
# ===========================================================================
set(AMR_TARGET "host" CACHE STRING "构建目标：host | target")
set_property(CACHE AMR_TARGET PROPERTY STRINGS host target)
option(AMR_OTA_APP "Build offset application only; requires a separate Bootloader" OFF)
option(AMR_OTA_MIGRATION_READONLY "Permanent motion inhibit for the migration baseline" OFF)
if(AMR_OTA_MIGRATION_READONLY AND NOT AMR_OTA_APP)
    message(FATAL_ERROR "Migration readonly requires the explicit OTA application")
endif()

option(AMR_ENABLE_MICROROS "Build the STM32 micro-ROS task" OFF)
option(AMR_RK_INTEGRATION "Unified low-speed RK/algorithm integration profile; no bench ownership" OFF)
option(AMR_ENABLE_VELOCITY_TOPICS "v0.4.0 native Twist, mechanism velocity and local HOME" OFF)
option(AMR_RAISED_SPEED_TEST "Wheels raised only: explicit 1m/s velocity commissioning envelope" OFF)
if(AMR_RAISED_SPEED_TEST AND (NOT AMR_ENABLE_VELOCITY_TOPICS OR NOT AMR_RK_INTEGRATION))
    message(FATAL_ERROR "Raised speed test requires the explicit RK velocity Topic profile")
endif()
option(AMR_ENABLE_BMS_TCP "Enable BMS TCP transport and DevicePollTask integration" OFF)
option(AMR_OTA_TCP_RESOURCES "Reserve TCP resources for readonly OTA bringup; no listener task" OFF)
option(AMR_OTA_STORAGE_ADAPTER "Retain real RTOS storage adapter, no automatic invocation" OFF)
option(AMR_OTA_TCP_SERVER "QUERY-only diagnostic server; motion policy separately gated" OFF)
option(AMR_OTA_QUERY_INTEGRATION "Normal motion + read-only QUERY, never OTA writes" OFF)
option(AMR_OTA_UPLOAD_INTEGRATION "Normal motion + explicit inhibited candidate upload; no STAGE/reset" OFF)
option(AMR_OTA_ALLOW_UNSIGNED_UPLOAD_LAB "Explicit laboratory-only unsigned candidate acceptance" OFF)
if(AMR_OTA_UPLOAD_INTEGRATION AND (NOT AMR_OTA_TCP_SERVER OR NOT AMR_OTA_STORAGE_ADAPTER OR
   AMR_OTA_QUERY_INTEGRATION OR AMR_OTA_MIGRATION_READONLY OR NOT AMR_OTA_ALLOW_UNSIGNED_UPLOAD_LAB))
    message(FATAL_ERROR "Upload requires exclusive normal upload profile and explicit unsigned laboratory opt-in")
endif()
if(AMR_OTA_QUERY_INTEGRATION AND (NOT AMR_OTA_TCP_SERVER OR NOT AMR_OTA_STORAGE_ADAPTER OR AMR_OTA_MIGRATION_READONLY))
    message(FATAL_ERROR "Integration QUERY requires server/storage and normal motion policy")
endif()
if(AMR_OTA_TCP_SERVER AND NOT AMR_OTA_STORAGE_ADAPTER)
    message(FATAL_ERROR "QUERY server requires isolated readonly storage adapter")
endif()
if(AMR_OTA_STORAGE_ADAPTER AND NOT AMR_OTA_TCP_RESOURCES)
    message(FATAL_ERROR "Storage adapter requires isolated readonly TCP resource profile")
endif()
if(AMR_OTA_TCP_RESOURCES AND (NOT AMR_TARGET STREQUAL "target" OR
   NOT AMR_OTA_APP OR (NOT AMR_OTA_MIGRATION_READONLY AND NOT AMR_OTA_QUERY_INTEGRATION AND NOT AMR_OTA_UPLOAD_INTEGRATION) OR NOT AMR_ENABLE_BMS_TCP))
    message(FATAL_ERROR "OTA TCP resources require target + OTA app + (permanent readonly or explicit integration QUERY) + BMS TCP")
endif()
option(AMR_ENABLE_STARTUP_SUPERVISOR "Enable vehicle startup supervision and IN03 local recovery" OFF)
option(AMR_STARTUP_READONLY "Startup integration: inhibit all motion and automatic HOME" ON)
option(AMR_STARTUP_IN03_ENABLED "Confirmed wired low-active IN03 local reset button" OFF)
option(AMR_ENABLE_SOC_BENCH "Stationary-only SOC cap injection mailbox; restore non-bench image after test" OFF)
option(AMR_ENABLE_LIGHT_CMD "Enable micro-ROS light_cmd subscription (requires regenerated libmicroros)" OFF)
option(AMR_ENABLE_WHEEL_TRACE "Capture one bounded wheel startup trace in RAM" OFF)
option(AMR_ENABLE_TARGET_SUBMIT_TRACE "Record successful CAN target submissions only; no command injection" OFF)
option(AMR_ENABLE_ODOM_GAP_BENCH "One-shot stationary odometry input-gap bench; requires held ESTOP" OFF)
option(AMR_ENABLE_LIFT_ACTION "Lift task runtime integration; commissioning gates remain mandatory" OFF)
option(AMR_ENABLE_LIFT_ROS_ACTION "Standard ROS Lift Action endpoints; requires matching generated library" OFF)
option(AMR_ENABLE_ROTATE_ACTION "Rotation runtime and standard ROS Action" OFF)
option(AMR_ROTATE_MOTION_ENABLED "Allow rotation motion (automatic HOME has a separate switch)" OFF)
option(AMR_ROTATE_AUTO_HOME "Allow once-per-boot automatic rotation HOME when motion is permitted" ON)
if(AMR_ENABLE_SOC_BENCH AND (NOT AMR_ENABLE_STARTUP_SUPERVISOR OR NOT AMR_STARTUP_IN03_ENABLED
   OR AMR_ROTATE_AUTO_HOME))
    message(FATAL_ERROR "SOC bench requires startup supervision, IN03 and automatic rotation HOME disabled")
endif()
if(AMR_ENABLE_ROTATE_ACTION AND (NOT AMR_ENABLE_MICROROS OR NOT AMR_ENABLE_LIFT_ACTION OR
   AMR_ENABLE_LIFT_JOG_BENCH OR AMR_LIGHT_BENCH))
    message(FATAL_ERROR "Rotate requires micro-ROS and shared mechanism runtime without legacy benches")
endif()
if(AMR_ROTATE_MOTION_ENABLED AND NOT AMR_ENABLE_ROTATE_ACTION)
    message(FATAL_ERROR "Rotate movement requires its Action runtime")
endif()
option(AMR_ENABLE_LIFT_AUDIT "One-shot node3 read-only brake/drive parameter audit" OFF)
option(AMR_ENABLE_ROTATE_AUDIT "One-shot node4 upload-only speed/stop parameter audit" OFF)
if(AMR_ENABLE_ROTATE_AUDIT AND (NOT AMR_ENABLE_ROTATE_ACTION OR AMR_ROTATE_MOTION_ENABLED OR
   AMR_ENABLE_LIFT_AUDIT OR AMR_LIFT_ACTION_COMMISSION_BENCH OR AMR_ENABLE_LIFT_JOG_BENCH))
    message(FATAL_ERROR "Rotation parameter audit requires its inhibited runtime and no lift motion profile")
endif()
option(AMR_ENABLE_LIFT_JOG_BENCH "One-shot experimental downward lift jog; blocks chassis commands" OFF)
option(AMR_LIFT_JOG_RETURN_UPPER "Fixed bench profile: upward return to upper edge, max 5s" OFF)
option(AMR_LIFT_JOG_LOWER_HOME "Empty-load raw lower-edge seek/backoff/fine experiment" OFF)
option(AMR_LIFT_JOG_LOWER_REPEAT "Three short lower-limit backoff/fine cycles" OFF)
option(AMR_LIFT_JOG_HOLD_DIAG "Read-only 96-sample rolling holding feedback diagnostic" OFF)
option(AMR_LIFT_HOLD_READONLY_BENCH "Powered-hold observation only; suppress chassis commands" OFF)
option(AMR_LIFT_ACTION_COMMISSION_BENCH "EMPTY-LOAD standard Lift Action, 0..5mm at 0.5mm/s" OFF)
option(AMR_LIFT_EXTENDED_COMMISSION_BENCH "EMPTY-LOAD extended Lift Action, 0..65mm up to 10mm/s" OFF)
option(AMR_LIFT_HEIGHT_MAP_BENCH "EMPTY-LOAD measured physical height, 0..65mm up to 1mm/s" OFF)
option(AMR_LIFT_HEIGHT_SPEED10_BENCH "EMPTY-LOAD measured-height 10mm/s commissioning only" OFF)
option(AMR_LIFT_LIMIT_REFERENCE_BENCH "EMPTY-LOAD 0/72mm endpoint references and 10mm overtravel guard" OFF)
if(AMR_LIFT_LIMIT_REFERENCE_BENCH AND NOT AMR_LIFT_HEIGHT_SPEED10_BENCH)
    message(FATAL_ERROR "Endpoint reference bench requires the isolated 10mm/s measured-height profile")
endif()
if(AMR_LIFT_HEIGHT_SPEED10_BENCH AND NOT AMR_LIFT_HEIGHT_MAP_BENCH)
    message(FATAL_ERROR "10mm/s measured-height bench requires the isolated height-map profile")
endif()
if(AMR_LIFT_HEIGHT_MAP_BENCH AND NOT AMR_LIFT_EXTENDED_COMMISSION_BENCH)
    message(FATAL_ERROR "Measured-height bench requires the exclusive extended Action commissioning profile")
endif()
if(AMR_LIFT_EXTENDED_COMMISSION_BENCH AND NOT AMR_LIFT_ACTION_COMMISSION_BENCH)
    message(FATAL_ERROR "Extended lift bench requires the exclusive standard Action commissioning profile")
endif()
if(AMR_LIFT_ACTION_COMMISSION_BENCH AND (NOT AMR_ENABLE_LIFT_ROS_ACTION OR
   NOT AMR_ENABLE_LIFT_ACTION OR NOT AMR_ENABLE_MICROROS OR AMR_ENABLE_LIFT_JOG_BENCH OR
   AMR_LIFT_HOLD_READONLY_BENCH OR AMR_LIGHT_BENCH))
    message(FATAL_ERROR "Lift commissioning requires standard Action and exclusive empty-load profile")
endif()
if(AMR_LIFT_HOLD_READONLY_BENCH AND (NOT AMR_ENABLE_LIFT_ACTION OR AMR_ENABLE_LIFT_JOG_BENCH))
    message(FATAL_ERROR "Holding observation requires lift runtime without jog mailbox")
endif()
if(AMR_LIFT_JOG_HOLD_DIAG AND NOT AMR_LIFT_JOG_LOWER_REPEAT)
    message(FATAL_ERROR "Holding diagnostic requires the isolated lower-repeat bench")
endif()
if(AMR_LIFT_JOG_LOWER_REPEAT AND NOT AMR_LIFT_JOG_LOWER_HOME)
    message(FATAL_ERROR "Lower repeat requires the lower-home isolated bench")
endif()
if(AMR_LIFT_JOG_LOWER_HOME AND (NOT AMR_ENABLE_LIFT_JOG_BENCH OR AMR_LIFT_JOG_RETURN_UPPER))
    message(FATAL_ERROR "Lower home requires isolated jog bench, with upper-return disabled")
endif()
if(AMR_LIFT_JOG_RETURN_UPPER AND NOT AMR_ENABLE_LIFT_JOG_BENCH)
    message(FATAL_ERROR "Upper-edge return requires the isolated lift jog bench")
endif()
if(AMR_ENABLE_LIFT_ROS_ACTION AND (NOT AMR_ENABLE_MICROROS OR NOT AMR_ENABLE_LIFT_ACTION))
    message(FATAL_ERROR "Lift ROS Action requires micro-ROS and lift runtime")
endif()
option(AMR_LIGHT_BENCH "Light-only hardware bench: skip CANopen, motion and mechanism task ticks" OFF)
option(AMR_FUNCTION_DEMO "EMPTY-LOAD sequential chassis/lift/rotate demo; explicit opt-in" OFF)
if(AMR_FUNCTION_DEMO)
    if(NOT AMR_ENABLE_MICROROS OR NOT AMR_ENABLE_BMS_TCP OR
       NOT AMR_ENABLE_LIFT_ROS_ACTION OR NOT AMR_LIFT_LIMIT_REFERENCE_BENCH OR
       NOT AMR_ENABLE_ROTATE_ACTION OR NOT AMR_ROTATE_MOTION_ENABLED OR
       AMR_LIGHT_BENCH OR AMR_ENABLE_LIFT_JOG_BENCH OR AMR_LIFT_HOLD_READONLY_BENCH OR
       AMR_ENABLE_LIFT_AUDIT OR AMR_ENABLE_ROTATE_AUDIT OR AMR_ENABLE_ODOM_GAP_BENCH)
        message(FATAL_ERROR "Function demo requires BMS, both enabled Actions and endpoint lift profile; incompatible benches must be OFF")
    endif()
endif()
if(AMR_RK_INTEGRATION)
    if(NOT AMR_ENABLE_MICROROS OR NOT AMR_ENABLE_BMS_TCP OR NOT AMR_ENABLE_LIGHT_CMD OR
       NOT AMR_ENABLE_STARTUP_SUPERVISOR OR AMR_STARTUP_READONLY OR NOT AMR_STARTUP_IN03_ENABLED OR
       NOT AMR_ENABLE_LIFT_ACTION OR (NOT AMR_ENABLE_LIFT_ROS_ACTION AND NOT AMR_ENABLE_VELOCITY_TOPICS) OR
       NOT AMR_ENABLE_ROTATE_ACTION OR NOT AMR_ROTATE_MOTION_ENABLED OR AMR_ROTATE_AUTO_HOME)
        message(FATAL_ERROR "RK integration requires both actions, local supervision/IN03, BMS/light and explicit HOME")
    endif()
    if(AMR_FUNCTION_DEMO OR AMR_ENABLE_SOC_BENCH OR AMR_LIGHT_BENCH OR
       AMR_ENABLE_LIFT_JOG_BENCH OR AMR_LIFT_HOLD_READONLY_BENCH OR
       AMR_LIFT_ACTION_COMMISSION_BENCH OR AMR_LIFT_EXTENDED_COMMISSION_BENCH OR
       AMR_LIFT_HEIGHT_MAP_BENCH OR AMR_LIFT_HEIGHT_SPEED10_BENCH OR AMR_LIFT_LIMIT_REFERENCE_BENCH OR
       AMR_ENABLE_LIFT_AUDIT OR AMR_ENABLE_ROTATE_AUDIT OR AMR_ENABLE_ODOM_GAP_BENCH OR
       AMR_ENABLE_WHEEL_TRACE OR AMR_LIFT_JOG_RETURN_UPPER OR AMR_LIFT_JOG_LOWER_HOME OR
       AMR_LIFT_JOG_LOWER_REPEAT OR AMR_LIFT_JOG_HOLD_DIAG)
        message(FATAL_ERROR "RK integration cannot be combined with demo, injection or isolated bench profiles")
    endif()
endif()
if(AMR_ENABLE_VELOCITY_TOPICS AND (NOT AMR_RK_INTEGRATION OR AMR_ENABLE_LIFT_ROS_ACTION))
    message(FATAL_ERROR "Velocity Topic profile requires unified RK runtime and no Lift ROS Action")
endif()
set(AMR_MICROROS_AGENT_IP "192.168.58.2" CACHE STRING
    "RK3576 wired-interface IP for the micro-ROS Agent")

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)   # 给 VS Code 的 IntelliSense 用

# ===========================================================================
# 调试信息：始终加 -g
#
# 本工程**不设置 CMAKE_BUILD_TYPE**，所以 CMake 不会自动带 -g/-O 任何一项 ——
# 结果是 ELF 里只有符号表、没有 DWARF：gdb 能按名字找到 main，却给不出行号与
# 局部变量，源码级调试实际不可用。这是实测踩到的（gdb 把 main 报成
# "Non-debugging symbols"）。
#
# 为什么不改用 CMAKE_BUILD_TYPE=RelWithDebInfo：那会连带引入 -O2，而当前是
# 无优化。**改变优化级别会改变时序** —— 对已经上板验证过实时行为的固件来说，
# 那是一次未经评审的行为变更。这里只补调试信息，不动代码生成。
#
# ✅ -g 只增加调试段，**不改变指令与数据**：.bin/.hex 逐字节不变，
#    Flash/RAM 占用不变，可复现构建的保证不受影响。
# ✅ 调试信息里的路径已被下面的 -ffile-prefix-map 重写为相对路径
#    （见该处注释），所以不会把构建机的绝对路径带进产物。
# ===========================================================================
if(NOT MSVC)
    add_compile_options(-g)
endif()

# ===========================================================================
# amr_core —— 双平台可编译的业务代码
#
# 这些源文件既能在 STM32 上跑，也能在 PC 上跑单测，这正是分层设计的核心收益：
# L3~L5 完全不依赖硬件，于是可以不等板子就开始开发和验证。
#
# 约束：加入本列表的源文件**不得**包含任何 FreeRTOS / HAL / LwIP 头文件，
#       一切平台相关能力必须经 interfaces/ 下的抽象获得。
# ===========================================================================
set(AMR_CORE_SOURCES
    services/snapshot/cmd_snapshot.c
    services/host_link/host_link.c
    services/host_link/velocity_topics.c
    services/diagnostics/firmware_diagnostics.c
    services/host_link/lift_action_link.c
    services/host_link/rotate_action_link.c
    services/host_link/light_command.c
    services/snapshot/state_snapshot.c
    services/snapshot/mechanism_status.c
    services/snapshot/drive_status.c
    services/snapshot/drive_odometry.c
    services/snapshot/wheel_odom_message.c
    control/chassis/planar_odometry.c
    services/watchdog/watchdog_service.c
    services/task_table/task_table.c
    # 安全脊柱：DI 消抖与安全表决都是纯逻辑，放这里才能上 PC 单测
    services/safety/di_filter.c
    services/safety/safety_supervisor.c
    services/safety/bms_motion_guard.c
    services/startup/startup_supervisor_core.c
    services/startup/startup_supervisor.c
    services/startup/startup_gate.c
    services/safety/safety_channel.c
    services/safety/safety_status.c
    services/log/log_service.c
    services/log/trace_history.c
    # L3 底盘差速解算与里程计：纯计算（无 IO / 无 float），必须能上 PC 单测 ——
    # 差速符号与限幅是最容易算错、又最难在台架上发现的两处。
    # ⚠️ 按 5.3 归属 L3 ⇒ 目录是 control/ 而**不是** services/：放在 services/
    #    会被分层检查当成 L5，等于放宽了它被允许包含的头文件（检查按顶层目录编号）。
    control/chassis/chassis_control.c
    # L3 命令仲裁（当前只做变化率平滑）：同样是纯逻辑，且**它的错误只能靠断言发现**
    # —— 平滑做得太松等于没做、太紧会让车"踩不动"，两种在台架上都只表现为"有点怪"。
    control/arbiter/cmd_arbiter.c
    # L3 机构运动环：本版做**方向门控**（限位只禁该方向）。它的存在本身是一条修复 ——
    # `amr_safety_dir_allowed()` 此前在生产代码里**没有任何调用者**：
    # 限位判定算出来了、测过了，然后被丢掉 ⇒ "举升到顶还继续顶"没人拦。
    control/mechanism/mechanism_control.c
    control/mechanism/mechanism_action.c
    control/mechanism/lift_height_map.c
    control/mechanism/lift_endpoint_reference.c
    control/mechanism/lift_runtime.c
    control/mechanism/mechanism_boot.c
    control/mechanism/rotate_action.c
    control/mechanism/rotate_runtime.c
    control/mechanism/lift_powered_hold.c
    control/mechanism/lift_jog_bench.c
    control/mechanism/lift_lower_home_bench.c
    # L1 CANopen 帧层：**发送口是注入的**，所以本文件不碰 HAL、能上 PC 单测。
    # 这一层要测的恰恰是台架上最难看出来的东西：报文字节序、SDO 超时与重试。
    drivers/canopen/canopen.c
    # L2 电机设备层：初始化是一条**时间敏感**的序列（§6.3.5：级间 10 ms 时
    # node2 就停在 Ready）。这类问题在台架上表现为"电机不动"，与一堆别的原因
    # 长得一样 ⇒ 必须在 PC 上把每条故障路径主动制造出来。
    drivers/motor/motor_device.c
    drivers/can_bus/can_tx_gate.c
    control/arbiter/zero_retry.c
    # L2 灯带设备层：场景分层 / 灯效 / RGB→RGBW / 组帧 —— 同样是纯逻辑。
    # 「同一输入必得同一输出」是这里的设计前提（`now` 显式传参），否则
    # 呼吸灯在某一帧到底多亮就只能靠肉眼判断，无法在 PC 上断言。
    drivers/dmx/dmx_device.c
    # L2 BMS 设备层：百维私有协议的组帧/校验/解析 —— 纯函数，不碰 HAL，可 PC 单测。
    # 传输（以太网转 RS485 串口服务器）由上层接入，本层只负责"字节 ↔ 字段"。
    drivers/bms/bms_device.c
    drivers/bms/bms_client.c
    control/bms/bms_status.c
    # L4 运动环：命令→驱动器值的**唯一**翻译处（镜像符号表在下游一处）。
    # 它判定的"为什么没动"有七八种，每种都要能被断言 ⇒ 必须上 PC 单测。
    control/motion/motion_control.c
    app/lift_autohome.c
)

add_library(amr_core STATIC ${AMR_CORE_SOURCES})
if(AMR_ENABLE_VELOCITY_TOPICS)
    target_compile_definitions(amr_core PUBLIC AMR_ENABLE_VELOCITY_TOPICS=1)
endif()
target_include_directories(amr_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/interfaces)
if(AMR_RK_INTEGRATION)
    set(AMR_CHASSIS_MAX_LINEAR_MM_S 100 CACHE STRING "Chassis linear ceiling: mm/s")
    set(AMR_CHASSIS_MAX_ANGULAR_MRAD_S 200 CACHE STRING "Chassis angular ceiling: mrad/s")
    set(AMR_LIFT_MAX_SPEED_UM_S 10000 CACHE STRING "Lift ceiling: um/s")
    set(AMR_ROTATE_MAX_SPEED_UDEG_S 100000000 CACHE STRING "Tray rotation ceiling: microdeg/s")
    foreach(limit IN ITEMS AMR_CHASSIS_MAX_LINEAR_MM_S AMR_CHASSIS_MAX_ANGULAR_MRAD_S
            AMR_LIFT_MAX_SPEED_UM_S AMR_ROTATE_MAX_SPEED_UDEG_S)
        if(NOT "${${limit}}" MATCHES "^[1-9][0-9]*$")
            message(FATAL_ERROR "${limit} must be a positive integer")
        endif()
        target_compile_definitions(amr_core PUBLIC ${limit}=${${limit}})
    endforeach()
    target_compile_definitions(amr_core PUBLIC AMR_RK_INTEGRATION=1)
    if(AMR_RAISED_SPEED_TEST)
        target_compile_definitions(amr_core PUBLIC AMR_RAISED_SPEED_TEST=1)
    endif()
endif()
if(NOT MSVC)
    target_link_libraries(amr_core PUBLIC m)
endif()

# 业务代码从严；厂商库（vendor/ Middlewares/）另行放行。
# 原因：GCC 12 以后警告变严，ST 的 HAL 源码会刷出大量警告，
#       按 11.1 的规定「第三方库可单独降级」，不把它们的警告算到我们头上。
if(MSVC)
    target_compile_options(amr_core PRIVATE /W4)
else()
    target_compile_options(amr_core PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()

# ---------------------------------------------------------------------------
# 可复现构建：把 __FILE__ 内嵌的绝对路径重写为相对仓库的路径
#
# 背景（实测）：FreeRTOS 内核的 configASSERT 会把 __FILE__ 编进 .rodata，
# 于是同一个提交在不同目录下构建会得到不同的二进制 ——
#   本地  E:/200 project/45 AMR/firmware/.../tasks.c   （78 字符）
#   克隆  E:/200 project/45 AMR/build/_v2/firmware/.../tasks.c （88 字符）
# 差值恰好是克隆路径多出的 build/_v2/（10 字符）。Flash 因此差 76 字节，
# .bin 的 SHA256 不同，"可复现构建"就成了一句空话。
#
# 除了可复现性，这条还有第二个意义：**不要把构建机的绝对路径带进固件**。
# 绝对路径会暴露开发者机器上的目录结构，出厂固件里没有任何理由包含它。
#
# -ffile-prefix-map 同时作用于 __FILE__（宏）与调试信息，是 GCC 8+ 的标准做法。
# 映射到 "." 使路径变成相对形式，与仓库位置彻底解耦。
# ---------------------------------------------------------------------------
if(NOT MSVC)
    target_compile_options(amr_core PRIVATE
        "-ffile-prefix-map=${CMAKE_CURRENT_SOURCE_DIR}=.")
endif()

# ===========================================================================
# 按目标分派
# ===========================================================================
add_library(amr_ota_core STATIC services/update/ota_update.c services/update/ota_boot.c services/update/ota_download.c
    services/update/ota_trial.c services/update/ota_protocol.c services/update/ota_worker.c
    services/update/ota_maintenance.c drivers/storage/ota_nor.c)
target_include_directories(amr_ota_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/interfaces)
if(NOT MSVC)
    target_compile_options(amr_ota_core PRIVATE -Wall -Wextra -Werror -Wpedantic)
endif()
# OTA core is deliberately not linked to the running application yet.
if(AMR_TARGET STREQUAL "host")

    enable_testing()
    add_subdirectory(tests)

elseif(AMR_TARGET STREQUAL "target")

    include(cmake/sources.cmake)

    add_executable(amr_firmware ${AMR_TARGET_SOURCES})
    target_compile_definitions(amr_firmware PRIVATE AMR_OTA_UPLOAD_INTEGRATION=$<BOOL:${AMR_OTA_UPLOAD_INTEGRATION}>)
    if(AMR_OTA_APP)
        if(AMR_OTA_UPLOAD_INTEGRATION)
            target_sources(amr_firmware PRIVATE app/ota_maintenance_board.c)
            target_link_options(amr_firmware PRIVATE -Wl,--undefined=amr_ota_upload_policy_marker)
            set_source_files_properties(app/ota_maintenance_board.c PROPERTIES COMPILE_OPTIONS "-Wextra;-Werror;-Wpedantic")
        endif()
        target_compile_definitions(amr_firmware PRIVATE AMR_OTA_QUERY_INTEGRATION=$<BOOL:${AMR_OTA_QUERY_INTEGRATION}>)
        if(AMR_OTA_QUERY_INTEGRATION)
            target_link_options(amr_firmware PRIVATE -Wl,--undefined=amr_ota_integration_query_marker)
        endif()
        if(AMR_OTA_STORAGE_ADAPTER)
            target_sources(amr_firmware PRIVATE app/ota_storage_board.c)
            target_link_options(amr_firmware PRIVATE -Wl,--undefined=amr_ota_storage_create -Wl,--undefined=amr_ota_storage_marker)
            set_source_files_properties(app/ota_storage_board.c PROPERTIES COMPILE_OPTIONS "-Wextra;-Werror;-Wpedantic")
        endif()
        if(AMR_OTA_TCP_SERVER)
            target_link_options(amr_firmware PRIVATE -Wl,--undefined=amr_ota_query_policy_marker)
            target_sources(amr_firmware PRIVATE app/ota_tcp_board.c services/update/ota_stationary.c)
            target_compile_definitions(amr_firmware PRIVATE AMR_OTA_TCP_SERVER=1)
            set_source_files_properties(app/ota_tcp_board.c services/update/ota_stationary.c PROPERTIES COMPILE_OPTIONS "-Wextra;-Werror;-Wpedantic")
        endif()
        target_compile_definitions(amr_firmware PRIVATE AMR_OTA_TCP_RESOURCES=$<BOOL:${AMR_OTA_TCP_RESOURCES}>)
        if(NOT AMR_ENABLE_STARTUP_SUPERVISOR OR NOT AMR_ENABLE_VELOCITY_TOPICS)
            message(FATAL_ERROR "OTA application requires the supervised velocity profile")
        endif()
        target_sources(amr_firmware PRIVATE platform/ota_vectors.c platform/ota_handoff.c app/ota_trial_board.c)
        target_compile_definitions(amr_firmware PRIVATE AMR_OTA_APP=1)
        target_compile_definitions(amr_firmware PRIVATE
            AMR_OTA_MIGRATION_READONLY=$<BOOL:${AMR_OTA_MIGRATION_READONLY}>)
        target_link_options(amr_firmware PRIVATE -Wl,--undefined=amr_ota_migration_readonly_marker)
        target_link_libraries(amr_firmware PRIVATE amr_ota_core)
        set_source_files_properties(platform/ota_vectors.c platform/ota_handoff.c app/ota_trial_board.c PROPERTIES
            COMPILE_OPTIONS "-Wextra;-Werror;-Wpedantic")
        target_link_options(amr_firmware PRIVATE
            -Wl,--defsym=__amr_ota_app=1 -Wl,--wrap=SystemInit)
    endif()

    # -----------------------------------------------------------------------
    # 产物加 .elf 后缀
    #
    # GCC 工具链下 CMake 默认产出的可执行文件**不带扩展名**（amr_firmware）。
    # 而 cortex-debug / pyOCD / OpenOCD 的配置与文档普遍期望 .elf，
    # 工作区的 .vscode/launch.json 也写的是 amr_firmware.elf ——
    # 不加这个后缀，上板调试时会因为"找不到可执行文件"而失败，
    # 而那正是最需要调试工具可用的时刻。
    # -----------------------------------------------------------------------
    set_target_properties(amr_firmware PROPERTIES SUFFIX ".elf")

    # 启动文件用汇编预处理（.s 小写扩展名 CMake 默认不预处理，
    # 但里面用了 #include 与宏，必须过 cpp）。
    # ⚠️ 只对 .s 设 ASM —— 不要把同目录的 system_stm32f4xx.c 一起圈进来。
    set_source_files_properties(${AMR_STARTUP_ASM} PROPERTIES LANGUAGE ASM)

    target_include_directories(amr_firmware PRIVATE ${AMR_TARGET_INCLUDES})
    if(AMR_ENABLE_STARTUP_SUPERVISOR)
        if(NOT AMR_ENABLE_BMS_TCP OR NOT AMR_ENABLE_MICROROS OR
           NOT AMR_ENABLE_LIFT_ACTION OR NOT AMR_ENABLE_ROTATE_ACTION OR
           AMR_ENABLE_LIFT_JOG_BENCH OR AMR_LIGHT_BENCH OR AMR_FUNCTION_DEMO)
            message(FATAL_ERROR "Startup requires BMS, micro-ROS and both actions without legacy/demo ownership")
        endif()
        target_sources(amr_firmware PRIVATE app/startup_board.c)
        target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_STARTUP_SUPERVISOR=1
            AMR_STARTUP_READONLY=$<BOOL:${AMR_STARTUP_READONLY}>
            AMR_STARTUP_IN03_ENABLED=$<BOOL:${AMR_STARTUP_IN03_ENABLED}>)
        if(AMR_ENABLE_SOC_BENCH)
            target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_SOC_BENCH=1)
        endif()
        if(NOT MSVC)
            set_source_files_properties(app/startup_board.c PROPERTIES
                COMPILE_OPTIONS "-Wextra;-Werror;-Wpedantic;-fstack-usage")
        endif()
    endif()
    if(AMR_ENABLE_LIFT_ACTION)
        if(AMR_LIGHT_BENCH)
            message(FATAL_ERROR "Lift runtime requires full mechanism task mode")
        endif()
        target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_LIFT_ACTION=1)
        if(AMR_FUNCTION_DEMO)
            target_compile_definitions(amr_firmware PRIVATE AMR_FUNCTION_DEMO=1)
        endif()
        if(AMR_LIFT_ACTION_COMMISSION_BENCH)
            target_compile_definitions(amr_firmware PRIVATE AMR_LIFT_ACTION_COMMISSION_BENCH=1)
        endif()
        if(AMR_LIFT_EXTENDED_COMMISSION_BENCH)
            target_compile_definitions(amr_firmware PRIVATE AMR_LIFT_EXTENDED_COMMISSION_BENCH=1)
        endif()
        if(AMR_LIFT_HEIGHT_MAP_BENCH)
            target_compile_definitions(amr_firmware PRIVATE AMR_LIFT_HEIGHT_MAP_BENCH=1)
        endif()
        if(AMR_LIFT_HEIGHT_SPEED10_BENCH)
            target_compile_definitions(amr_firmware PRIVATE AMR_LIFT_HEIGHT_SPEED10_BENCH=1)
        endif()
        if(AMR_LIFT_LIMIT_REFERENCE_BENCH)
            target_compile_definitions(amr_firmware PRIVATE AMR_LIFT_LIMIT_REFERENCE_BENCH=1)
        endif()
        if(AMR_LIFT_HOLD_READONLY_BENCH)
            target_compile_definitions(amr_firmware PRIVATE AMR_LIFT_HOLD_READONLY_BENCH=1)
        endif()
    endif()
    if(AMR_ENABLE_LIFT_AUDIT)
        if(NOT AMR_ENABLE_LIFT_ACTION OR AMR_LIGHT_BENCH)
            message(FATAL_ERROR "Lift audit requires full lift runtime task mode")
        endif()
        target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_LIFT_AUDIT=1)
    endif()
    if(AMR_ENABLE_ROTATE_AUDIT)
        target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_ROTATE_AUDIT=1)
    endif()
    if(AMR_ENABLE_LIFT_JOG_BENCH)
        if(NOT AMR_ENABLE_LIFT_ACTION OR NOT AMR_ENABLE_MICROROS OR AMR_LIGHT_BENCH)
            message(FATAL_ERROR "Lift jog bench requires full lift runtime and micro-ROS")
        endif()
        target_sources(amr_firmware PRIVATE app/lift_jog_board.c)
        target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_LIFT_JOG_BENCH=1)
        target_compile_definitions(amr_firmware PRIVATE AMR_LIFT_JOG_RETURN_UPPER=$<BOOL:${AMR_LIFT_JOG_RETURN_UPPER}>)
        target_compile_definitions(amr_firmware PRIVATE AMR_LIFT_JOG_LOWER_HOME=$<BOOL:${AMR_LIFT_JOG_LOWER_HOME}>)
        target_compile_definitions(amr_firmware PRIVATE AMR_LIFT_JOG_LOWER_REPEAT=$<BOOL:${AMR_LIFT_JOG_LOWER_REPEAT}>)
        target_compile_definitions(amr_firmware PRIVATE AMR_LIFT_JOG_HOLD_DIAG=$<BOOL:${AMR_LIFT_JOG_HOLD_DIAG}>)
    endif()

    if(AMR_ENABLE_TARGET_SUBMIT_TRACE)
        target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_TARGET_SUBMIT_TRACE=1)
    endif()
    if(AMR_ENABLE_WHEEL_TRACE)
        target_sources(amr_firmware PRIVATE app/wheel_trace.c app/stop_timing.c)
        target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_WHEEL_TRACE=1)
    endif()
    if(AMR_ENABLE_ODOM_GAP_BENCH)
        if(NOT AMR_ENABLE_MICROROS OR AMR_LIGHT_BENCH)
            message(FATAL_ERROR "Odometry gap bench requires full micro-ROS task mode")
        endif()
        target_sources(amr_firmware PRIVATE app/odom_gap_bench.c)
        target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_ODOM_GAP_BENCH=1)
    endif()
    if(AMR_ENABLE_BMS_TCP)
        target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_BMS_TCP=1)
    endif()

    if(AMR_ENABLE_LIGHT_CMD)
        target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_LIGHT_CMD=1)
    endif()
    if(AMR_LIGHT_BENCH)
        target_compile_definitions(amr_firmware PRIVATE AMR_LIGHT_BENCH=1)
    endif()

    if(AMR_ENABLE_VELOCITY_TOPICS)
        target_sources(amr_firmware PRIVATE app/mechanism_topics.c app/velocity_state.c)
        file(GLOB_RECURSE identity_files CONFIGURE_DEPENDS
            "${CMAKE_CURRENT_SOURCE_DIR}/app/*.c" "${CMAKE_CURRENT_SOURCE_DIR}/app/*.h"
            "${CMAKE_CURRENT_SOURCE_DIR}/interfaces/*.h" "${CMAKE_CURRENT_SOURCE_DIR}/control/*.c"
            "${CMAKE_CURRENT_SOURCE_DIR}/services/*.c" "${CMAKE_CURRENT_SOURCE_DIR}/config/*.h"
            "${CMAKE_CURRENT_SOURCE_DIR}/drivers/*.c" "${CMAKE_CURRENT_SOURCE_DIR}/drivers/*.h"
            "${CMAKE_CURRENT_SOURCE_DIR}/platform/*.c" "${CMAKE_CURRENT_SOURCE_DIR}/platform/*.h"
            "${CMAKE_CURRENT_SOURCE_DIR}/comm/*.c" "${CMAKE_CURRENT_SOURCE_DIR}/comm/*.h"
            "${CMAKE_CURRENT_SOURCE_DIR}/cmake/*.cmake"
            "${CMAKE_CURRENT_SOURCE_DIR}/ros_msgs/amr_msgs/msg/*.msg")
        list(APPEND identity_files "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt"
            "${CMAKE_CURRENT_SOURCE_DIR}/vendor/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_eth.c"
            "${CMAKE_CURRENT_SOURCE_DIR}/vendor/STM32F4xx_HAL_Driver/Inc/stm32f4xx_hal_eth.h"
            "${CMAKE_CURRENT_SOURCE_DIR}/ld/STM32F407ZETx.ld"
            "${CMAKE_CURRENT_SOURCE_DIR}/cmake/rk-velocity-topics.cmake"
            "${CMAKE_CURRENT_SOURCE_DIR}/microros/colcon-velocity-topics.meta")
        list(APPEND identity_files "${AMR_MICROROS_LIB_DIR}/libmicroros.a")
        list(SORT identity_files)
        set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${identity_files})
        set(identity "${AMR_MICROROS_AGENT_IP};${CMAKE_C_COMPILER_VERSION};${CMAKE_BUILD_TYPE};${CMAKE_C_FLAGS};${CMAKE_C_FLAGS_DEBUG};${CMAKE_C_FLAGS_RELEASE};${CMAKE_C_FLAGS_RELWITHDEBINFO};${CMAKE_C_FLAGS_MINSIZEREL}")
        get_cmake_property(identity_cache CACHE_VARIABLES)
        list(SORT identity_cache)
        foreach(key IN LISTS identity_cache)
            if(key MATCHES "^AMR_")
                get_property(kind CACHE "${key}" PROPERTY TYPE)
                if(kind STREQUAL "BOOL")
                    string(APPEND identity "${key}=${${key}};")
                endif()
            endif()
        endforeach()
        foreach(source IN LISTS identity_files)
            file(SHA256 "${source}" source_hash)
            string(APPEND identity "${source_hash};")
        endforeach()
        string(SHA256 identity_hash "${identity}")
        string(SUBSTRING "${identity_hash}" 0 8 build_id)
        target_compile_definitions(amr_firmware PRIVATE "AMR_FIRMWARE_BUILD_ID=0x${build_id}u")
        file(WRITE "${CMAKE_BINARY_DIR}/source-config-id.txt" "${build_id}\n${identity_hash}\n")
    endif()
    if(AMR_ENABLE_MICROROS)
        if(AMR_ENABLE_ROTATE_ACTION)
            target_sources(amr_firmware PRIVATE app/rotate_board.c)
            if(NOT AMR_ENABLE_VELOCITY_TOPICS)
                target_sources(amr_firmware PRIVATE app/rotate_ros_action.c)
            endif()
            target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_ROTATE_ACTION=1
                AMR_ROTATE_MOTION_ENABLED=$<BOOL:${AMR_ROTATE_MOTION_ENABLED}>
                AMR_ROTATE_AUTO_HOME=$<BOOL:${AMR_ROTATE_AUTO_HOME}>)
            if(NOT MSVC)
                set_source_files_properties(app/rotate_ros_action.c app/rotate_board.c PROPERTIES
                    COMPILE_OPTIONS "-Wextra;-Werror;-Wpedantic")
            endif()
        endif()
        set(AMR_MICROROS_LIB_DIR "${CMAKE_CURRENT_SOURCE_DIR}/build/microros/libmicroros"
            CACHE PATH "Directory with generated libmicroros.a and include/")
        if(AMR_ENABLE_VELOCITY_TOPICS AND (NOT EXISTS "${AMR_MICROROS_LIB_DIR}/include/amr_msgs/msg/mechanism_command.h"
            OR NOT EXISTS "${AMR_MICROROS_LIB_DIR}/include/amr_msgs/msg/firmware_diagnostics.h"
            OR EXISTS "${AMR_MICROROS_LIB_DIR}/include/amr_msgs/action/lift.h"))
            message(FATAL_ERROR "Velocity Topics require a clean v0.4.1 SDK without legacy Actions")
        endif()
        if(AMR_ENABLE_VELOCITY_TOPICS)
            if(NOT EXISTS "${AMR_MICROROS_LIB_DIR}/interfaces_manifest.json")
                message(FATAL_ERROR "Missing verified micro-ROS interfaces_manifest.json; regenerate the SDK")
            endif()
            file(READ "${AMR_MICROROS_LIB_DIR}/interfaces_manifest.json" sdk_manifest)
            string(JSON sdk_version GET "${sdk_manifest}" interface_version)
            string(JSON sdk_library_hash GET "${sdk_manifest}" library_sha256)
            file(SHA256 "${AMR_MICROROS_LIB_DIR}/libmicroros.a" actual_library_hash)
            if(NOT sdk_version EQUAL 401 OR NOT actual_library_hash STREQUAL sdk_library_hash)
                message(FATAL_ERROR "micro-ROS library version/hash mismatch")
            endif()
            file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/ros_msgs/amr_msgs/CMakeLists.txt" message_rows REGEX "\"msg/.*[.]msg\"")
            foreach(row IN LISTS message_rows)
                string(REGEX MATCH "msg/[^\"]+[.]msg" message "${row}")
                string(JSON recorded_hash GET "${sdk_manifest}" message_files "${message}")
                file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/ros_msgs/amr_msgs/${message}" actual_hash)
                if(NOT actual_hash STREQUAL recorded_hash)
                    message(FATAL_ERROR "micro-ROS message changed since library build: ${message}")
                endif()
            endforeach()
            string(JSON recorded_meta GET "${sdk_manifest}" meta_sha256)
            file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/microros/colcon-velocity-topics.meta" actual_meta)
            if(NOT recorded_meta STREQUAL actual_meta)
                message(FATAL_ERROR "micro-ROS entity/transport meta changed since library build")
            endif()
        endif()
        if(AMR_ENABLE_LIFT_ROS_ACTION)
            if(NOT AMR_ENABLE_LIFT_ACTION)
                message(FATAL_ERROR "Lift ROS Action requires lift task runtime")
            endif()
            if(NOT EXISTS "${AMR_MICROROS_LIB_DIR}/include/amr_msgs/action/lift.h")
                message(FATAL_ERROR "Lift Action requires regenerated libmicroros with Lift.action")
            endif()
            target_sources(amr_firmware PRIVATE app/lift_ros_action.c)
            target_compile_definitions(amr_firmware PRIVATE AMR_ENABLE_LIFT_ROS_ACTION=1)
            if(NOT MSVC)
                set_source_files_properties(app/lift_ros_action.c PROPERTIES
                    COMPILE_OPTIONS "-Wextra;-Werror;-Wpedantic")
            endif()
        endif()
        if(NOT EXISTS "${AMR_MICROROS_LIB_DIR}/libmicroros.a")
            message(FATAL_ERROR
                "Missing ${AMR_MICROROS_LIB_DIR}/libmicroros.a; run tools/build_microros.sh on a Docker host")
        endif()
        target_include_directories(amr_firmware PRIVATE
            "${AMR_MICROROS_LIB_DIR}/include"
            "${CMAKE_CURRENT_SOURCE_DIR}/comm/microros")
        target_compile_definitions(amr_firmware PRIVATE
            AMR_ENABLE_MICROROS=1
            "AMR_MICROROS_AGENT_IP=\"${AMR_MICROROS_AGENT_IP}\"")
        target_link_libraries(amr_firmware PRIVATE
            "${AMR_MICROROS_LIB_DIR}/libmicroros.a")
    endif()

    target_compile_definitions(amr_firmware PRIVATE
        USE_HAL_DRIVER
        STM32F407xx
    )

    # amr_core 提供 L3~L6 的业务代码；临界区实现由 platform/ 提供
    target_link_libraries(amr_firmware PRIVATE amr_core)

    # 与 amr_core 同样的路径重写（理由见该处注释）：
    # 厂商与内核源码里的 __FILE__ 会内嵌绝对路径，必须一并消除。
    # ⚠️ 编译选项带空格（本仓库路径含空格），必须整体作为一个参数传入，
    #    否则会被拆成两段导致编译失败。
    if(NOT MSVC)
        target_compile_options(amr_firmware PRIVATE
            "-ffile-prefix-map=${CMAKE_CURRENT_SOURCE_DIR}=.")
    endif()

    # 从 CCM 之外的存储器加载，并把栈放 SRAM（见 ld/STM32F407ZETx.ld 注释）
    target_link_options(amr_firmware PRIVATE
        -T${CMAKE_CURRENT_SOURCE_DIR}/ld/STM32F407ZETx.ld
        -Wl,-Map=${CMAKE_BINARY_DIR}/amr_firmware.map
        -Wl,--cref
    )

    # -----------------------------------------------------------------------
    # 警告分级策略
    #
    # 整体（含厂商库）：只开 -Wall。
    #   厂商代码在 -Wextra 下会冒出大量 unused-parameter 之类的噪声
    #   （例如 ST 的 hal_pwr.c / hal_flash_ex.c / hal_exti.c），
    #   按 11.1「第三方库可单独降级」处理，不把它们的风格问题算到我们头上。
    #
    # 我们自己的源文件：-Wall -Wextra -Werror -Wpedantic。
    # -----------------------------------------------------------------------
    if(NOT MSVC)
        target_compile_options(amr_firmware PRIVATE -Wall)

        set(AMR_OWN_SOURCES
            ${AMR_PLATFORM_SOURCES}
            ${AMR_DRIVER_SOURCES}
            ${AMR_APP_SOURCES}
            # LwIP 移植层虽然是"适配三方库"，但代码是我们写的、要我们负责，
            # 因此按业务代码标准要求。
            "${AMR_ROOT}/comm/lwip_port/sys_arch.c"
        )
        set_source_files_properties(${AMR_OWN_SOURCES} PROPERTIES
            COMPILE_OPTIONS "-Wextra;-Werror;-Wpedantic")

        # 厂商源码显式降到只留 -Wall（已经不再加 -Wextra，这里作二次保险，
        # 也便于将来有人把 -Wextra 加回 target 级别时不会误伤）
        set_source_files_properties(${AMR_VENDOR_SOURCES} PROPERTIES
            COMPILE_OPTIONS "-Wno-unused-parameter")
    endif()

    # -----------------------------------------------------------------------
    # 产物：elf -> hex（烧录用）/ bin / 容量报告
    # -----------------------------------------------------------------------
    add_custom_command(TARGET amr_firmware POST_BUILD
        COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:amr_firmware> ${CMAKE_BINARY_DIR}/amr_firmware.hex
        COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:amr_firmware> ${CMAKE_BINARY_DIR}/amr_firmware.bin
        COMMAND ${CMAKE_SIZE} $<TARGET_FILE:amr_firmware>
        COMMENT "生成 hex / bin 并报告容量"
    )

else()

    message(FATAL_ERROR
        "AMR_TARGET 只能是 host 或 target，当前为 '${AMR_TARGET}'")

endif()
