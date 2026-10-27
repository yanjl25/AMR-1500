# Explicit wheels-raised commissioning. Not a release of the ground-driving envelope.
include("${CMAKE_CURRENT_LIST_DIR}/rk-velocity-topics.cmake")
set(AMR_RAISED_SPEED_TEST ON CACHE BOOL "Wheels raised only, maximum linear speed 1m/s" FORCE)
set(AMR_CHASSIS_MAX_LINEAR_MM_S 1000 CACHE STRING "Raised-wheel legacy linear ceiling: mm/s" FORCE)
