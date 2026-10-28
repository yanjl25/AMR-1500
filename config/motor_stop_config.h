#ifndef AMR_MOTOR_STOP_CONFIG_H
#define AMR_MOTOR_STOP_CONFIG_H
/* Driver 606C units: 17942 / rpm. Normal zero-command stop proof permits
 * +/-1 rpm (about +/-4.6 mm/s at the current 100 mm, 227:100 chassis).
 * Target 60FF must still be exactly zero. ESTOP torque-release proof is separate. */
#define AMR_MOTOR_STOP_SPEED_RAW 17942
#define AMR_MOTOR_STOP_SAMPLE_TTL_US 100000u
#define AMR_MOTOR_STOP_POLL_US 50000u
#endif
