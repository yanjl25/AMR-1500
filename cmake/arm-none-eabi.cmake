# ===========================================================================
# CMake 交叉编译工具链文件：Arm GNU Toolchain → STM32F407ZET6 (Cortex-M4F)
#
# 用法：
#   cmake --fresh -S firmware -B build/target -G Ninja -DAMR_TARGET=target \
#         "-DCMAKE_TOOLCHAIN_FILE=E:/200 project/45 AMR/firmware/cmake/arm-none-eabi.cmake"
#
# ⚠️ PowerShell 会把 "-D...CMAKE_TOOLCHAIN_FILE=...cmake" 里的 ".cmake" 当成
#    独立参数吃掉，所以整个 -D 参数必须加引号；路径也建议用绝对路径
#    （相对路径在 CMake 4 里是按 build 目录解析的）。
# ===========================================================================

set(CMAKE_SYSTEM_NAME      Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

# ---------------------------------------------------------------------------
# 工具链版本 —— 显式钉死，不依赖 PATH
#
# 为什么必须钉：
#   本机曾同时存在 GCC 10.3-2021.10 与 13.2.Rel1 两套工具链，而 13.2 的安装
#   程序**没有把自己写进 PATH**。结果就是：在终端里手测 `arm-none-eabi-gcc
#   --version` 看到 13.2，而 CMake 通过 PATH 找到的却是 10.3.1 —— 两边对不上。
#   这类"隐式版本漂移"在嵌入式项目里排查成本极高（生成的机器码、警告、
#   内建函数行为都可能不同），所以这里改为显式指定，找不到就直接报错。
#
# 换工具链：-DAMR_TOOLCHAIN_ROOT=<新的根目录>
# ---------------------------------------------------------------------------
set(AMR_TOOLCHAIN_ROOT "F:/Program Files/13.2 Rel1" CACHE PATH
    "Arm GNU Toolchain 根目录（其中应含 bin/arm-none-eabi-gcc.exe）")

set(AMR_TOOLCHAIN_PREFIX "arm-none-eabi-")
set(AMR_TOOLCHAIN_BIN    "${AMR_TOOLCHAIN_ROOT}/bin")

if(NOT EXISTS "${AMR_TOOLCHAIN_BIN}/${AMR_TOOLCHAIN_PREFIX}gcc.exe")
    message(FATAL_ERROR
        "指定的工具链根目录下找不到编译器：\n"
        "    ${AMR_TOOLCHAIN_BIN}/${AMR_TOOLCHAIN_PREFIX}gcc.exe\n"
        "\n"
        "本项目的构建系统**刻意不自动回退到 PATH** —— 因为静默换编译器会带来\n"
        "难以定位的差异。请显式指定：\n"
        "    -DAMR_TOOLCHAIN_ROOT=<Arm GNU Toolchain 根目录>\n"
        "\n"
        "当前默认值来自 firmware/cmake/arm-none-eabi.cmake。")
endif()

# HINTS 优先于 PATH，从而真正做到"钉住"
find_program(CMAKE_C_COMPILER   NAMES ${AMR_TOOLCHAIN_PREFIX}gcc
             HINTS "${AMR_TOOLCHAIN_BIN}" REQUIRED)
find_program(CMAKE_ASM_COMPILER NAMES ${AMR_TOOLCHAIN_PREFIX}gcc
             HINTS "${AMR_TOOLCHAIN_BIN}" REQUIRED)
find_program(CMAKE_OBJCOPY      NAMES ${AMR_TOOLCHAIN_PREFIX}objcopy
             HINTS "${AMR_TOOLCHAIN_BIN}" REQUIRED)
find_program(CMAKE_SIZE         NAMES ${AMR_TOOLCHAIN_PREFIX}size
             HINTS "${AMR_TOOLCHAIN_BIN}" REQUIRED)
find_program(CMAKE_GDB          NAMES ${AMR_TOOLCHAIN_PREFIX}gdb
             HINTS "${AMR_TOOLCHAIN_BIN}" REQUIRED)

# ---------------------------------------------------------------------------
# 把实际使用的版本打出来 —— 下次"以为用的是 A、其实是 B"时一眼能看到
# ---------------------------------------------------------------------------
execute_process(
    COMMAND "${CMAKE_C_COMPILER}" --version
    OUTPUT_VARIABLE AMR_GCC_VERSION_RAW
    ERROR_QUIET
    OUTPUT_STRIP_TRAILING_WHITESPACE)
string(REGEX REPLACE "[\r\n].*" "" AMR_GCC_VERSION "${AMR_GCC_VERSION_RAW}")

message(STATUS "AMR 工具链根目录 : ${AMR_TOOLCHAIN_ROOT}")
message(STATUS "AMR 编译器       : ${AMR_GCC_VERSION}")

# 交叉编译时无法直接链接出可执行文件（此时还没有链接脚本），
# 让 CMake 用「编译成静态库」的方式做编译器探测，否则 configure 阶段就会失败。
set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

# ---------------------------------------------------------------------------
# Cortex-M4F 编译选项
#   -mcpu=cortex-m4 / -mthumb          : 指令集
#   -mfpu=fpv4-sp-d16 -mfloat-abi=hard : 硬件单精度浮点
#   -ffunction-sections -fdata-sections: 配合 --gc-sections 剔除未用代码
#   -fno-common                        : 防止多个 .c 里同名全局变量被静默合并
#   -fstack-usage                      : 生成 .su 文件，量化每个函数栈深度
#                                        （对第 6 章的任务栈预算很有用）
# ---------------------------------------------------------------------------
set(AMR_CPU_FLAGS "-mcpu=cortex-m4 -mthumb -mfpu=fpv4-sp-d16 -mfloat-abi=hard")

set(CMAKE_C_FLAGS_INIT
    "${AMR_CPU_FLAGS} -ffunction-sections -fdata-sections -fno-common -fstack-usage")

set(CMAKE_ASM_FLAGS_INIT
    "${AMR_CPU_FLAGS} -x assembler-with-cpp")

set(CMAKE_EXE_LINKER_FLAGS_INIT
    "${AMR_CPU_FLAGS} -Wl,--gc-sections -Wl,--print-memory-usage -specs=nano.specs -specs=nosys.specs")

# 只使用目标平台的头文件与库，不要在宿主机上乱找
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)
