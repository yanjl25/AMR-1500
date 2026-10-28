# ===========================================================================
# 目标固件的源文件清单
#
# 原则：**显式列出，不做无脑全量递归**。
#   硬石的 Keil 工程把 38 个 HAL 模块全编进去了（含 cec/dac/dma2d/i2s/qspi/
#   rng/rtc/sdram/wwdg 等我们根本用不到的），在这个 512 KB Flash 的板子上
#   是纯浪费 —— micro-ROS 静态库本身就不小。这里精简到实际需要的模块。
#
# 精简依据：DEVELOPMENT_GUIDE.md 4 章硬件接口规划 + 附录 C 板载资源清单。
# ===========================================================================

set(AMR_ROOT        "${CMAKE_CURRENT_SOURCE_DIR}")

# ⚠️ 厂商目录叫 vendor/，**不是** Drivers/
#
# 原厂商目录名 `Drivers` 与指南 5.3 规定的、我们自己的 L2 层 `drivers/`
# 只差一个大小写。Windows 不区分大小写，实测二者曾是**同一个目录**（各
# 1023 个文件），所以本机构建能过；一旦到 Linux/CI（大小写敏感）就会变成
# 两个目录，构建行为随之改变 —— 直接威胁可复现构建。
#
# 2026-09-28 改名为 vendor/ 彻底消除歧义，把 drivers/ 留给 L2 层。
# 变量名同步改为 AMR_VENDOR：它现在指向第三方代码，旧名会误导读者。
set(AMR_VENDOR      "${AMR_ROOT}/vendor")
set(AMR_MW          "${AMR_ROOT}/Middlewares/Third_Party")
set(AMR_HAL_SRC     "${AMR_VENDOR}/STM32F4xx_HAL_Driver/Src")
set(AMR_HAL_INC     "${AMR_VENDOR}/STM32F4xx_HAL_Driver/Inc")
set(AMR_CMSIS_DEV   "${AMR_VENDOR}/CMSIS/Device/ST/STM32F4xx")
set(AMR_LWIP        "${AMR_MW}/LwIP")
set(AMR_FREERTOS    "${AMR_MW}/FreeRTOS-Kernel")

# ---------------------------------------------------------------------------
# CMSIS 启动文件与系统初始化
#   用官方 GCC 版启动文件（硬石给的是 Keil 版，语法不兼容 GCC）。
# ---------------------------------------------------------------------------
# 启动文件（汇编，需预处理）与 CMSIS 系统初始化（C）必须分开列出：
# 混在一个变量里会让 set_source_files_properties(... LANGUAGE ASM) 把 .c 也当汇编编。
set(AMR_STARTUP_ASM
    "${AMR_CMSIS_DEV}/Source/Templates/gcc/startup_stm32f407xx.s"
)
set(AMR_SYSTEM_SRC
    "${AMR_CMSIS_DEV}/Source/Templates/system_stm32f4xx.c"
)

# ---------------------------------------------------------------------------
# HAL —— 只保留实际用到的 22 个模块
#
# 去掉的（省 Flash）：adc, adc_ex, cec, crc(留), dac, dac_ex, dma2d, i2s,
#   i2s_ex, irda, qspi, rng, rtc, rtc_ex, sdram, usart, wwdg
# ---------------------------------------------------------------------------
set(AMR_HAL_SOURCES
    # 基础设施
    "${AMR_HAL_SRC}/stm32f4xx_hal.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_cortex.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_rcc.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_rcc_ex.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_gpio.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_dma.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_dma_ex.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_pwr.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_pwr_ex.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_exti.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_flash.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_flash_ex.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_flash_ramfunc.c"

    # 时基与脉冲输出（4 路高速脉冲输出）
    "${AMR_HAL_SRC}/stm32f4xx_hal_tim.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_tim_ex.c"

    # 通信：以太网（主链路）、CAN（CANopen 电机）、UART（BMS 485 + DMX）
    "${AMR_HAL_SRC}/stm32f4xx_hal_eth.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_can.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_uart.c"

    # 存储：W25Q128（SPI Flash）与 AT24C64（I2C EEPROM）
    "${AMR_HAL_SRC}/stm32f4xx_hal_spi.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_i2c.c"

    # 看门狗与硬件 CRC
    "${AMR_HAL_SRC}/stm32f4xx_hal_iwdg.c"
    "${AMR_HAL_SRC}/stm32f4xx_hal_crc.c"
)

# ---------------------------------------------------------------------------
# LwIP 2.1.2
#   core / ipv4 / api 用 glob（模块多且稳定），netif 只取 ethernet.c ——
#   同目录下的 lowpan6/slipif/zepif 我们用不到，显式排除。
# ---------------------------------------------------------------------------
file(GLOB AMR_LWIP_CORE CONFIGURE_DEPENDS "${AMR_LWIP}/src/core/*.c")
file(GLOB AMR_LWIP_IPV4 CONFIGURE_DEPENDS "${AMR_LWIP}/src/core/ipv4/*.c")
file(GLOB AMR_LWIP_API  CONFIGURE_DEPENDS "${AMR_LWIP}/src/api/*.c")

# ---------------------------------------------------------------------------
# 排序是**必须的**，不是整理癖
#
# file(GLOB) 返回的顺序取决于文件系统的目录项顺序，同一份源码在不同机器、
# 不同克隆目录下可能得到不同的排列。源文件顺序决定链接顺序，链接顺序又会
# 改变各段的排布与对齐填充 —— 结果是「同样的源码编出不同的 .bin 哈希」。
#
# 实测：加排序之前，本地构建 55240 B，同一提交的全新克隆构建 55316 B，
#       RAM 完全一致而 Flash 差 76 字节，正是对齐填充被挪动的表现。
#
# 排序后两侧产物逐字节相同，「可复现构建」才是真的，而不是一句愿望。
# ---------------------------------------------------------------------------
list(SORT AMR_LWIP_CORE)
list(SORT AMR_LWIP_IPV4)
list(SORT AMR_LWIP_API)

set(AMR_LWIP_SOURCES
    ${AMR_LWIP_CORE}
    ${AMR_LWIP_IPV4}
    ${AMR_LWIP_API}
    "${AMR_LWIP}/src/netif/ethernet.c"
    # 我们的移植层（替代 ST 的 CMSIS-RTOS2 版本）
    "${AMR_ROOT}/comm/lwip_port/sys_arch.c"
)

set(AMR_LWIP_INCLUDES
    "${AMR_LWIP}/src/include"
    "${AMR_ROOT}/comm/lwip_port"
)

# ---------------------------------------------------------------------------
# FreeRTOS —— 官方内核（含 GCC 版 Cortex-M4F 移植层）
#   硬石那份只有 IAR/RVDS 版 port，GCC 编不过，故改用官方仓库。
#   cmsis_os.c（CMSIS-RTOS v1 包装）刻意不用：多余抽象层。
# ---------------------------------------------------------------------------
set(AMR_FREERTOS_SOURCES
    "${AMR_FREERTOS}/tasks.c"
    "${AMR_FREERTOS}/queue.c"
    "${AMR_FREERTOS}/list.c"
    # timers.c 刻意不编：configUSE_TIMERS = 0（见 config/FreeRTOSConfig.h
    # [AMR-11]），编进来只是白占 Flash。将来若启用软件定时器，
    # 这里要一起加回来，否则链接期才会发现符号缺失。
    "${AMR_FREERTOS}/event_groups.c"
    "${AMR_FREERTOS}/stream_buffer.c"
    "${AMR_FREERTOS}/portable/GCC/ARM_CM4F/port.c"
    "${AMR_FREERTOS}/portable/MemMang/heap_4.c"
)

set(AMR_FREERTOS_INCLUDES
    "${AMR_FREERTOS}/include"
    "${AMR_FREERTOS}/portable/GCC/ARM_CM4F"
)

# ---------------------------------------------------------------------------
# 本项目自己的层（L0 平台 + L1 通信）
#   L2~L6 目前只有可在 PC 上编译的纯逻辑，见顶层 CMakeLists 的 amr_core
# ---------------------------------------------------------------------------
set(AMR_PLATFORM_SOURCES
    "${AMR_ROOT}/platform/stm32f4xx_it.c"
    "${AMR_ROOT}/platform/stm32f4xx_hal_msp.c"
    "${AMR_ROOT}/platform/hal_timebase.c"
    "${AMR_ROOT}/platform/freertos_hooks.c"
    "${AMR_ROOT}/platform/freertos_stats.c"
    "${AMR_ROOT}/platform/syscalls.c"
    "${AMR_ROOT}/platform/ethernetif.c"
    "${AMR_ROOT}/platform/watchdog.c"
    # 临界区的目标端实现 —— amr_core 里的 services/ 依赖它。
    # 主机端对应文件是 tests/host/critical_host.c，两者二选一。
    "${AMR_ROOT}/platform/critical_freertos.c"
)

set(AMR_APP_SOURCES
    "${AMR_ROOT}/app/bms_hold.c"
    "${AMR_ROOT}/app/main.c"
    "${AMR_ROOT}/app/net.c"
    "${AMR_ROOT}/app/shutdown.c"
    "${AMR_ROOT}/app/tasks.c"
    "${AMR_ROOT}/app/supervisor.c"
)

if(AMR_ENABLE_MICROROS)
    list(APPEND AMR_APP_SOURCES "${AMR_ROOT}/app/microros_task.c")
    list(APPEND AMR_PLATFORM_SOURCES
        "${AMR_ROOT}/platform/rtos_heap_ccm.c"
        "${AMR_ROOT}/comm/microros/allocator.c"
        "${AMR_ROOT}/comm/microros/time.c"
        "${AMR_ROOT}/comm/microros/udp_transport.c")
endif()

if(AMR_ENABLE_BMS_TCP)
    list(APPEND AMR_PLATFORM_SOURCES "${AMR_ROOT}/comm/bms/tcp_link.c")
    list(APPEND AMR_APP_SOURCES "${AMR_ROOT}/app/bms_task.c")
endif()

# ---------------------------------------------------------------------------
# L2 设备抽象层
#
# 目录名是 drivers/（小写）。⚠️ 与厂商目录无关：
#   厂商目录原名 Drivers/，与它只差一个大小写，在 Windows 下是同一个目录、
#   到 Linux/CI 会变成两个目录 —— 2026-09-28 已把厂商目录改名为 vendor/，
#   把 drivers/ 让给 L2 层。详见 cmake/sources.cmake 顶部 AMR_VENDOR 的说明。
#
# 本层直接操作 GPIO/HAL，因此**只在目标端编译**（不进 amr_core）。
# ---------------------------------------------------------------------------
set(AMR_DRIVER_SOURCES
    "${AMR_ROOT}/drivers/can_bus/can_bus.c"
    "${AMR_ROOT}/drivers/safety_io/safety_io.c"
    "${AMR_ROOT}/drivers/status_led/status_led.c"
    # 灯带物理层：USART3 + Break/MAB 波形要碰 HAL ⇒ 只能目标端编。
    # （协议/组帧那半在 amr_core 里，见顶层 CMakeLists）
    "${AMR_ROOT}/drivers/dmx/dmx_link.c"
)

# ---------------------------------------------------------------------------
# 统一聚合
# ---------------------------------------------------------------------------
set(AMR_TARGET_SOURCES
    ${AMR_STARTUP_ASM}
    ${AMR_SYSTEM_SRC}
    ${AMR_HAL_SOURCES}
    ${AMR_LWIP_SOURCES}
    ${AMR_FREERTOS_SOURCES}
    ${AMR_PLATFORM_SOURCES}
    ${AMR_DRIVER_SOURCES}
    ${AMR_APP_SOURCES}
)

set(AMR_TARGET_INCLUDES
    "${AMR_ROOT}/config"
    "${AMR_ROOT}/interfaces"
    "${AMR_ROOT}/platform"
    "${AMR_HAL_INC}"
    "${AMR_HAL_INC}/Legacy"
    "${AMR_CMSIS_DEV}/Include"
    "${AMR_VENDOR}/CMSIS/Include"
    ${AMR_FREERTOS_INCLUDES}
    ${AMR_LWIP_INCLUDES}
)

# ---------------------------------------------------------------------------
# 厂商源码聚合 —— 供顶层 CMake 单独降级警告等级
#
# 依据 11.1：「编译警告至少启用 -Wall -Wextra -Werror，第三方库可单独降级」。
#
# 注意这里收的是**第三方源码**，不含我们自己写的 comm/lwip_port/*（那是我们的
# 代码，要按业务代码的标准要求）。AMR_LWIP_SOURCES 因为把两者混在一起，
# 所以拆开列。
# ---------------------------------------------------------------------------
set(AMR_VENDOR_SOURCES
    ${AMR_STARTUP_ASM}
    ${AMR_SYSTEM_SRC}
    ${AMR_HAL_SOURCES}
    ${AMR_LWIP_CORE}
    ${AMR_LWIP_IPV4}
    ${AMR_LWIP_API}
    "${AMR_LWIP}/src/netif/ethernet.c"
    ${AMR_FREERTOS_SOURCES}
)
