#ifndef AMR_VELOCITY_TOPICS_H
#define AMR_VELOCITY_TOPICS_H
#include "amr_types.h"

/* ROS SI boundary only. No source clock, sequence or synthetic TTL fields. */
/* 10Hz refresh while controlling. Twist silence for 800ms, axes for 500ms zeros the channel;
 * it is not a fault, does not invalidate HOME and requires no manual reset.
 * Agent liveness is checked independently. */
#define AMR_VELOCITY_RX_TIMEOUT_US 500000u
#define AMR_TWIST_RX_TIMEOUT_US 800000u
typedef struct { double linear[3], angular[3]; } amr_twist_input_t;
typedef struct { double lift_velocity, rotate_velocity; } amr_mechanism_input_t;
typedef struct { int64_t lift_um_s, rotate_udeg_s; } amr_mechanism_velocity_t;
typedef enum {
    VT_REJECT_NONE, VT_REJECT_NONFINITE, VT_REJECT_COMPONENT,
    VT_REJECT_REPRESENTATION, VT_REJECT_NOT_READY, VT_REJECT_SAFETY,
    VT_REJECT_OFFLINE, VT_REJECT_HOME, VT_REJECT_RECOVERY
} amr_velocity_reject_t;
typedef struct {
    uint32_t received, rejected, clamped, age_ms;
    uint16_t last_reject;
    bool timed_out; /* Compatibility field: normal idle expiry never raises it. */
} amr_velocity_channel_status_t;

/* Initialize before scheduler. Other calls are task-context, bounded and
 * internally protected. Inputs are copied; no allocation or retained pointer.
 * MicroRosTask alone receives. MechanismTask alone renews readiness each tick.
 * Losing readiness/Agent/startup epoch discards both channels, never replays.
 * Readiness may remain true for a charging chassis; missing mechanism permits
 * clears mechanism goals independently on each readiness renewal.
 * Finite over-limit values clamp; malformed values reject the entire message
 * without refreshing its lease. AMR_OK is receipt, not drive execution. */
void amr_velocity_topics_init(void);
void amr_velocity_topics_set_online(bool online);
void amr_velocity_topics_ready(bool ready,amr_velocity_reject_t reason,amr_time_us_t now);
amr_rc_t amr_velocity_topics_twist(const amr_twist_input_t *msg, amr_time_us_t now);
amr_rc_t amr_velocity_topics_mechanism(const amr_mechanism_input_t *msg, amr_time_us_t now);
bool amr_velocity_topics_read(amr_time_us_t now, amr_mechanism_velocity_t *out);
void amr_velocity_topics_status(amr_time_us_t now, amr_velocity_channel_status_t out[2]);
#endif
