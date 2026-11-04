# Laboratory candidate reception only. STAGE and reboot are not bound.
include("${CMAKE_CURRENT_LIST_DIR}/ota-application.cmake")
set(AMR_OTA_TCP_RESOURCES ON CACHE BOOL "Maintenance TCP resources" FORCE)
set(AMR_OTA_STORAGE_ADAPTER ON CACHE BOOL "Candidate-only storage adapter" FORCE)
set(AMR_OTA_TCP_SERVER ON CACHE BOOL "Maintenance/upload server" FORCE)
set(AMR_OTA_UPLOAD_INTEGRATION ON CACHE BOOL "Explicit maintenance upload" FORCE)
