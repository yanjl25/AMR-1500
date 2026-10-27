#ifndef AMR_WHEEL_ODOM_CONFIG_H
#define AMR_WHEEL_ODOM_CONFIG_H
/* Raw encoder odometry. TF and sensor fusion stay with the algorithm side.
 * Covariances are provisional conservative configuration, NOT measured noise.
 * All entries are variances in SI units; unobserved axes must not look exact. */
#define AMR_WHEEL_ODOM_TOPIC "/wheel/odom"
#define AMR_WHEEL_ODOM_PUBLISH_PERIOD_MS 20u /* 50Hz, moving and stationary */
#define AMR_WHEEL_ODOM_FRAME "odom"
#define AMR_WHEEL_ODOM_CHILD_FRAME "base_link"
#define AMR_WHEEL_ODOM_POSITION_VARIANCE 0.01
#define AMR_WHEEL_ODOM_YAW_VARIANCE 0.04
#define AMR_WHEEL_ODOM_LINEAR_VARIANCE 0.01
#define AMR_WHEEL_ODOM_ANGULAR_VARIANCE 0.04
#define AMR_WHEEL_ODOM_UNOBSERVED_VARIANCE 1000000.0
#endif
