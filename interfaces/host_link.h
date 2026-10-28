/** Host command boundary shared by the ROS task and the control loop. */
#ifndef AMR_HOST_LINK_H
#define AMR_HOST_LINK_H

#include "amr_types.h"

/* Keep a received command alive for at most one 200 ms stop window. */
#define AMR_HOST_CMD_MAX_TTL_MS 200u

typedef struct {
    uint32_t seq;
    int32_t stamp_sec;
    uint32_t stamp_nanosec;
    uint32_t valid_for_ms;
    int32_t linear_mm_s;
    int32_t angular_mrad_s;
    uint8_t mode;       /* 0 stop, 1 velocity; emergency stop is local only. */
    bool enable;
} amr_host_motion_t;

typedef struct {
    uint32_t accepted;
    uint32_t rejected;
    uint32_t last_seq;
    bool agent_online;
    /* Last rejection is retained across subsequent accepts and disconnects.
     * Offline snapshot only; not a new ROS wire field or permission override. */
    amr_rc_t last_reject_rc;
    amr_time_us_t last_reject_at;
    int64_t last_reject_epoch_ns;
    amr_host_motion_t last_reject_command;
} amr_host_link_stats_t;

void amr_host_link_init(void);
/**
 * IF-02 / REQ-02: task-context, synchronous command validation and copy.
 * MicroRosTask is the single caller/writer; not an ISR entry point. The caller
 * owns msg and may release it on return. Initialize before making the link
 * online; epoch_now_ns must be the synchronized Agent clock, while local_now
 * is the monotonic uint32 microsecond clock used by the control loop.
 *
 * seq must be nonzero and newer within the signed half-range. TTL is 1..200 ms;
 * elapsed source age is deducted (rounded up to ms), future tolerance is 20 ms.
 * Invalid/duplicate commands do not refresh the existing command or TTL.
 * AMR_OK means accepted into the snapshot, not executed or mechanically stopped.
 * PARAM: malformed message; NOT_READY: Agent offline; STATE: BMS motion gate
 * inhibited (including startup/no sample and a loss latch); TIMEOUT: age/remaining
 * TTL; snapshot errors (including a safety latch) propagate unchanged.
 * All rejected calls increment rejected, including msg == NULL.
 */
amr_rc_t amr_host_link_receive(const amr_host_motion_t *msg,
                               amr_time_us_t local_now, int64_t epoch_now_ns);
/** Single owner only. Offline invalidates the command and resets last_seq for
 * a new session, preserving the ESTOP latch and cumulative counters. */
void amr_host_link_set_online(bool online);
/** Synchronous copy; NULL is ignored. No internal lock: use from the owning
 * task, or provide external exclusion when reading concurrently. */
void amr_host_link_get_stats(amr_host_link_stats_t *out);

#endif
