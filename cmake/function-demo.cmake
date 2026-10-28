# Explicit EMPTY-LOAD profile: cmake -C <this file> ... (never loaded by default).
# Agent IP, ARM toolchain and matching amr_msgs0.3 static library are supplied
# by the build command. Flashing and physical demo remain separate operations.
set(AMR_TARGET target CACHE STRING "Target platform" FORCE)
foreach(flag IN ITEMS AMR_FUNCTION_DEMO AMR_ENABLE_MICROROS AMR_ENABLE_BMS_TCP
        AMR_ENABLE_LIGHT_CMD AMR_ENABLE_LIFT_ACTION AMR_ENABLE_LIFT_ROS_ACTION
        AMR_ENABLE_ROTATE_ACTION AMR_ROTATE_MOTION_ENABLED
        AMR_LIFT_ACTION_COMMISSION_BENCH AMR_LIFT_EXTENDED_COMMISSION_BENCH
        AMR_LIFT_HEIGHT_MAP_BENCH AMR_LIFT_HEIGHT_SPEED10_BENCH
        AMR_LIFT_LIMIT_REFERENCE_BENCH)
    set(${flag} ON CACHE BOOL "Explicit empty-load six-step demo" FORCE)
endforeach()
foreach(flag IN ITEMS AMR_LIGHT_BENCH AMR_ENABLE_LIFT_JOG_BENCH
        AMR_LIFT_HOLD_READONLY_BENCH AMR_ENABLE_LIFT_AUDIT AMR_ENABLE_ROTATE_AUDIT
        AMR_ENABLE_ODOM_GAP_BENCH AMR_ENABLE_WHEEL_TRACE AMR_LIFT_JOG_RETURN_UPPER
        AMR_LIFT_JOG_LOWER_HOME AMR_LIFT_JOG_LOWER_REPEAT AMR_LIFT_JOG_HOLD_DIAG)
    set(${flag} OFF CACHE BOOL "Incompatible bench disabled in function demo" FORCE)
endforeach()
