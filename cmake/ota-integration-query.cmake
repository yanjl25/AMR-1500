# Normal supervised motion + QUERY only. No storage writes or remote reset.
include("${CMAKE_CURRENT_LIST_DIR}/ota-application.cmake")
set(AMR_OTA_TCP_RESOURCES ON CACHE BOOL "TCP pools for integration QUERY" FORCE)
set(AMR_OTA_STORAGE_ADAPTER ON CACHE BOOL "Read-only storage adapter" FORCE)
set(AMR_OTA_TCP_SERVER ON CACHE BOOL "QUERY only" FORCE)
set(AMR_OTA_QUERY_INTEGRATION ON CACHE BOOL "Normal motion with read-only diagnostics" FORCE)
