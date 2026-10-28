#include "host_link.h"

#include "cmd_snapshot.h"
#include "safety_supervisor.h"
#include "critical.h"
#include "startup_supervisor.h"

static amr_host_link_stats_t s_stats;

static amr_rc_t reject(const amr_host_motion_t *msg, amr_time_us_t now,
                       int64_t epoch_ns, amr_rc_t rc)
{
    s_stats.rejected++;
    s_stats.last_reject_rc = rc;
    s_stats.last_reject_at = now;
    s_stats.last_reject_epoch_ns = epoch_ns;
    s_stats.last_reject_command = msg != NULL ? *msg : (amr_host_motion_t){0};
    return rc;
}

void amr_host_link_init(void)
{
    s_stats = (amr_host_link_stats_t){0};
    cmd_snapshot_init();
}

amr_rc_t amr_host_link_receive(const amr_host_motion_t *msg,
                               amr_time_us_t local_now, int64_t epoch_now_ns)
{
    cmd_chassis_t cmd;
    amr_rc_t rc;
    int64_t source_ns;
    int64_t age_ns;
    uint32_t remaining_ms;

    if (msg == NULL) {
        return reject(msg, local_now, epoch_now_ns, AMR_ERR_PARAM);
    }
    if (!s_stats.agent_online) {
        return reject(msg, local_now, epoch_now_ns, AMR_ERR_NOT_READY);
    }
    if (!amr_safety_bms_motion_allowed()) {
        return reject(msg, local_now, epoch_now_ns, AMR_ERR_STATE);
    }
    if ((msg->seq == 0u) ||
        ((s_stats.last_seq != 0u) &&
         ((int32_t)(msg->seq - s_stats.last_seq) <= 0)) ||
        (msg->stamp_sec <= 0) ||
        (msg->stamp_nanosec >= 1000000000u) ||
        (epoch_now_ns <= 0) ||
        (msg->valid_for_ms == 0u) ||
        (msg->valid_for_ms > AMR_HOST_CMD_MAX_TTL_MS) ||
        (msg->mode > 1u) ||
        ((msg->mode == 0u) &&
         (msg->enable || (msg->linear_mm_s != 0) || (msg->angular_mrad_s != 0))) ||
        ((msg->mode == 1u) && !msg->enable &&
         ((msg->linear_mm_s != 0) || (msg->angular_mrad_s != 0)))) {
        return reject(msg, local_now, epoch_now_ns, AMR_ERR_PARAM);
    }

    source_ns = ((int64_t)msg->stamp_sec * 1000000000LL) +
                (int64_t)msg->stamp_nanosec;
    age_ns = epoch_now_ns - source_ns;
    /* Reject delayed DDS queue contents and implausibly future timestamps.
     * A small future margin covers time-sync and sender scheduling jitter. */
    if ((age_ns < -20000000LL) ||
        (age_ns >= (int64_t)msg->valid_for_ms * 1000000LL)) {
        return reject(msg, local_now, epoch_now_ns, AMR_ERR_TIMEOUT);
    }
    remaining_ms = msg->valid_for_ms;
    if (age_ns > 0) {
        remaining_ms -= (uint32_t)((age_ns + 999999LL) / 1000000LL);
    }
    if (remaining_ms == 0u) {
        /* cmd_snapshot uses ttl=0 to mean forever; never pass it through. */
        return reject(msg, local_now, epoch_now_ns, AMR_ERR_TIMEOUT);
    }
    const uint32_t source_age_us = age_ns <= 0 ? 0u : (uint32_t)((age_ns + 999LL) / 1000LL);
    if (msg->mode != 0u && !amr_startup_command_allowed(SS_P_CHASSIS, local_now, source_age_us)) {
        return reject(msg, local_now, epoch_now_ns, AMR_ERR_NOT_READY);
    }

    cmd.linear = msg->linear_mm_s;
    cmd.angular = msg->angular_mrad_s;
    cmd.mode = (msg->mode == 0u) ? CMD_MODE_STOP : CMD_MODE_VELOCITY;
    cmd.enable = msg->enable;

    /* The first check is a fast rejection. Recheck and publish atomically so
     * SafetyTask cannot trip/invalidate between permission and command write. */
    amr_critical_enter();
    rc = amr_safety_bms_motion_allowed() && (msg->mode == 0u ||
         amr_startup_command_allowed(SS_P_CHASSIS, local_now, source_age_us))
         ? cmd_snapshot_write_chassis(&cmd, msg->seq, local_now, remaining_ms * 1000u)
         : AMR_ERR_STATE;
    amr_critical_exit();
    if (rc == AMR_OK) {
        s_stats.last_seq = msg->seq;
        s_stats.accepted++;
    } else {
        (void)reject(msg, local_now, epoch_now_ns, rc);
    }
    return rc;
}

void amr_host_link_set_online(bool online)
{
    if (!online) {
        cmd_snapshot_invalidate();
        s_stats.last_seq = 0u; /* A restarted sender begins a new sequence. */
    }
    s_stats.agent_online = online;
}

void amr_host_link_get_stats(amr_host_link_stats_t *out)
{
    if (out != NULL) {
        *out = s_stats;
    }
}
