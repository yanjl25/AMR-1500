#ifndef AMR_HOST_COMMAND_GATE_H
#define AMR_HOST_COMMAND_GATE_H
/* Explicit RK integration and the historical demo own normal ROS chassis
 * input. Legacy mechanism-only benches keep their previous isolation. */
#if (defined(AMR_RK_INTEGRATION) && AMR_RK_INTEGRATION) || \
    (defined(AMR_FUNCTION_DEMO) && AMR_FUNCTION_DEMO)
#define AMR_HOST_COMMAND_CALLBACK_ENABLED 1
#elif (defined(AMR_ENABLE_LIFT_JOG_BENCH) && AMR_ENABLE_LIFT_JOG_BENCH) || \
      (defined(AMR_LIFT_HOLD_READONLY_BENCH) && AMR_LIFT_HOLD_READONLY_BENCH) || \
      (defined(AMR_LIFT_ACTION_COMMISSION_BENCH) && AMR_LIFT_ACTION_COMMISSION_BENCH) || \
      (defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION)
#define AMR_HOST_COMMAND_CALLBACK_ENABLED 0
#else
#define AMR_HOST_COMMAND_CALLBACK_ENABLED 1
#endif
#endif
