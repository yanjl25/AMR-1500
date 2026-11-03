# Explicit v0.4.1 profile. Local HOME, no ROS Action servers or bench owners.
include("${CMAKE_CURRENT_LIST_DIR}/rk-integration.cmake")
set(AMR_RAISED_SPEED_TEST OFF CACHE BOOL "Use the RK operating speed limits below" FORCE)
# Unified operating ceilings: mm/s, mrad/s, um/s and microdeg/s.
set(AMR_CHASSIS_MAX_LINEAR_MM_S 2000 CACHE STRING "Chassis linear ceiling: 2 m/s" FORCE)
set(AMR_CHASSIS_MAX_ANGULAR_MRAD_S 500 CACHE STRING "Chassis angular ceiling: 0.5 rad/s" FORCE)
set(AMR_LIFT_MAX_SPEED_UM_S 20000 CACHE STRING "Lift ceiling: 20 mm/s" FORCE)
set(AMR_ROTATE_MAX_SPEED_UDEG_S 180000000 CACHE STRING "Tray rotation ceiling: 180 deg/s" FORCE)
set(AMR_ENABLE_VELOCITY_TOPICS ON CACHE BOOL "Twist and two-axis velocity Topic" FORCE)
set(AMR_ENABLE_LIFT_ROS_ACTION OFF CACHE BOOL "No external HOME/position" FORCE)
set(AMR_MICROROS_LIB_DIR "${CMAKE_CURRENT_LIST_DIR}/../build/soft_estop_20261103/libmicroros"
    CACHE PATH "Matching v0.4.1 SDK: two Services and 10s hard liveliness cleanup" FORCE)
