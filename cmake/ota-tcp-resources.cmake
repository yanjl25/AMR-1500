# Resource reservation only: no network worker, port bind or deployment.
include("${CMAKE_CURRENT_LIST_DIR}/ota-migration-baseline.cmake")
set(AMR_OTA_STORAGE_ADAPTER OFF CACHE BOOL "Resource profile does not bind storage" FORCE)
set(AMR_OTA_TCP_SERVER OFF CACHE BOOL "Resource profile does not create a server" FORCE)
set(AMR_OTA_TCP_RESOURCES ON CACHE BOOL "Readonly OTA TCP resource experiment" FORCE)
