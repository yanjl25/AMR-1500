# Offline offset-application build; no Bootloader or deploy operation implied.
include("${CMAKE_CURRENT_LIST_DIR}/rk-velocity-topics.cmake")
set(AMR_OTA_APP ON CACHE BOOL "Link application after reserved 64KiB Bootloader" FORCE)
