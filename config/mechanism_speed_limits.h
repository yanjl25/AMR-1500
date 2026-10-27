#ifndef AMR_MECHANISM_SPEED_LIMITS_H
#define AMR_MECHANISM_SPEED_LIMITS_H
/* Legacy/test defaults. RK builds override these from rk-velocity-topics.cmake.
 * Share ceilings between Topic admission and the mechanism control kernels. */
#ifndef AMR_LIFT_MAX_SPEED_UM_S
#define AMR_LIFT_MAX_SPEED_UM_S 10000
#endif
#ifndef AMR_ROTATE_MAX_SPEED_UDEG_S
#define AMR_ROTATE_MAX_SPEED_UDEG_S 100000000
#endif
#endif
