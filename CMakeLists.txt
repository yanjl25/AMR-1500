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
    services/snapshot/state_snapshot.c
    services/watchdog/watchdog_service.c
    services/task_table/task_table.c
    # 安全脊柱：DI 消抖与安全表决都是纯逻辑，放这里才能上 PC 单测
    services/safety/di_filter.c
    services/safety/safety_supervisor.c
    services/safety/safety_channel.c
    services/log/log_service.c
)

add_library(amr_core STATIC ${AMR_CORE_SOURCES})
target_include_directories(amr_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/interfaces)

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
if(AMR_TARGET STREQUAL "host")

    enable_testing()
    add_subdirectory(tests)

elseif(AMR_TARGET STREQUAL "target")

    include(cmake/sources.cmake)

    add_executable(amr_firmware ${AMR_TARGET_SOURCES})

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
