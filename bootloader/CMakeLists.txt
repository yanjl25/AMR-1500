cmake_minimum_required(VERSION 3.20)
project(amr_bootloader LANGUAGES C ASM)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
option(AMR_OTA_ALLOW_UNSIGNED_LAB "Explicit development-only unsigned install policy" OFF)
get_filename_component(ROOT "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)
set(CMSIS "${ROOT}/vendor/CMSIS/Device/ST/STM32F4xx")
set(STARTUP "${CMSIS}/Source/Templates/gcc/startup_stm32f407xx.s")
set_source_files_properties(${STARTUP} PROPERTIES LANGUAGE ASM)
add_executable(amr_bootloader boot_main.c boot_port.c
    "${ROOT}/platform/ota_handoff.c" "${ROOT}/services/update/ota_trial.c"
    "${ROOT}/services/update/ota_boot.c" "${ROOT}/services/update/ota_update.c"
    "${ROOT}/drivers/storage/ota_nor.c" ${STARTUP}
    "${CMSIS}/Source/Templates/system_stm32f4xx.c")
set_target_properties(amr_bootloader PROPERTIES SUFFIX .elf)
target_include_directories(amr_bootloader PRIVATE . "${ROOT}/interfaces" "${ROOT}/platform"
    "${ROOT}/vendor/CMSIS/Include" "${CMSIS}/Include")
target_compile_definitions(amr_bootloader PRIVATE STM32F407xx
    AMR_OTA_ALLOW_UNSIGNED_LAB=$<BOOL:${AMR_OTA_ALLOW_UNSIGNED_LAB}>)
target_compile_options(amr_bootloader PRIVATE -Os -g -Wall -Wextra -Werror -Wpedantic
    "-ffile-prefix-map=${ROOT}=.")
target_link_options(amr_bootloader PRIVATE "-L${ROOT}/ld"
    -nostartfiles
    -Wl,--undefined=amr_boot_policy_marker
    "-T${CMAKE_CURRENT_SOURCE_DIR}/STM32F407_boot.ld"
    "-Wl,-Map=${CMAKE_BINARY_DIR}/amr_bootloader.map")
set_property(TARGET amr_bootloader APPEND PROPERTY LINK_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/STM32F407_boot.ld")
file(GLOB identity_headers "${ROOT}/interfaces/ota_*.h")
set(identity_files ${identity_headers} "${CMAKE_CURRENT_SOURCE_DIR}/CMakeLists.txt"
    "${CMAKE_CURRENT_SOURCE_DIR}/STM32F407_boot.ld" "${CMAKE_CURRENT_SOURCE_DIR}/boot_main.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/boot_port.c" "${CMAKE_CURRENT_SOURCE_DIR}/boot_port.h"
    "${ROOT}/services/update/ota_boot.c" "${ROOT}/services/update/ota_update.c"
    "${ROOT}/services/update/ota_trial.c" "${ROOT}/platform/ota_handoff.c" "${ROOT}/platform/ota_handoff.h"
    "${ROOT}/drivers/storage/ota_nor.c" "${ROOT}/cmake/arm-none-eabi.cmake"
    ${STARTUP} "${CMSIS}/Source/Templates/system_stm32f4xx.c")
list(SORT identity_files)
set(identity "boot-abi2;${CMAKE_C_COMPILER_VERSION};${AMR_OTA_ALLOW_UNSIGNED_LAB};${CMAKE_C_FLAGS};${CMAKE_EXE_LINKER_FLAGS}")
foreach(input IN LISTS identity_files)
    file(SHA256 "${input}" digest)
    string(APPEND identity "${digest};")
endforeach()
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${identity_files})
string(SHA256 digest "${identity}")
string(SUBSTRING "${digest}" 0 8 build_id)
file(WRITE "${CMAKE_BINARY_DIR}/source-config-id.txt" "${build_id}\n${digest}\n")
target_compile_definitions(amr_bootloader PRIVATE AMR_BOOT_BUILD_ID=0x${build_id}u)
add_custom_command(TARGET amr_bootloader POST_BUILD
    COMMAND ${CMAKE_OBJCOPY} -O ihex $<TARGET_FILE:amr_bootloader> "${CMAKE_BINARY_DIR}/amr_bootloader.hex"
    COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:amr_bootloader> "${CMAKE_BINARY_DIR}/amr_bootloader.bin"
    COMMAND ${CMAKE_SIZE} $<TARGET_FILE:amr_bootloader>)
