# Offline offset-application build; no Bootloader or deploy operation implied.
include("${CMAKE_CURRENT_LIST_DIR}/rk-velocity-topics.cmake")
set(AMR_OTA_APP ON CACHE BOOL "Link application after reserved 64KiB Bootloader" FORCE)
set(AMR_OTA_QUERY_INTEGRATION OFF CACHE BOOL "Explicit integration QUERY profile only" FORCE)
set(AMR_OTA_UPLOAD_INTEGRATION OFF CACHE BOOL "Explicit upload profile only" FORCE)
set(AMR_OTA_MIGRATION_READONLY OFF CACHE BOOL "Normal OTA application policy" FORCE)
