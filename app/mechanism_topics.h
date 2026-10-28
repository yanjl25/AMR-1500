#ifndef AMR_MECHANISM_TOPICS_H
#define AMR_MECHANISM_TOPICS_H
#include "mechanism_boot.h"
/* First transition into MB_FAULT in this MCU boot. Cause fields never change
 * after capture; IN03 and later ESTOP events do not overwrite the evidence.
 * RAM only: a hardware/software reset clears it. No ROS layout changes. */
typedef struct {
    uint32_t events,stamp_us,previous_init_state,init_reason;
    uint32_t startup_state,startup_blocks,startup_permits,gate_age_us;
    uint32_t action_epoch,recovery_epoch,safety_latches,safety_age_us,bms_age_us;
    int32_t battery_current_ma;
    uint8_t di_bits,motor_online_bits,motor_status_seen_bits,motor_release_bits;
    uint8_t motor_state[4];int8_t motor_mode[4];
    uint16_t motor_status_word[4];
    uint32_t motor_faults[4],motor_status_age_us[4],motor_alive_age_us[4];
    bool valid,permitted,agent_online,link_wait,gate_fresh,safety_valid;
    bool lift_feedback_valid,rotate_feedback_valid,charging_inhibit;
} amr_mechanism_fault_snapshot_t;
void amr_mechanism_topics_tick(amr_time_us_t now);
void amr_mechanism_topics_read(mechanism_boot_t *out);
bool amr_mechanism_topics_fault_read(amr_mechanism_fault_snapshot_t *out);
bool amr_mechanism_topics_local_allowed(void);
#endif
