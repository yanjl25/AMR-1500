#ifndef AMR_AGENT_LINK_MONITOR_H
#define AMR_AGENT_LINK_MONITOR_H
#include <stdbool.h>
#include <stdint.h>
#include "../config/agent_link_config.h"
typedef enum {
    AMR_AGENT_EXIT_NONE, AMR_AGENT_EXIT_INIT, AMR_AGENT_EXIT_NET,
    AMR_AGENT_EXIT_PROBE, AMR_AGENT_EXIT_ODOM, AMR_AGENT_EXIT_SAFETY,
    AMR_AGENT_EXIT_MECHANISM, AMR_AGENT_EXIT_BATTERY, AMR_AGENT_EXIT_SYSTEM,
    AMR_AGENT_EXIT_ACTION, AMR_AGENT_EXIT_COUNT
} amr_agent_exit_t;
#define AMR_AGENT_STATE_TOPIC_COUNT 5u /* ODOM through SYSTEM, enum order */
typedef struct {
    uint32_t stamp_ms,reason,init_state,init_reason,startup_blocks,permits,
        action_epoch,recovery_epoch;
    int32_t code;
} amr_agent_exit_snapshot_t;
typedef struct {
    uint32_t session_starts,disconnects,init_failures;
    uint32_t probe_attempts,probe_failures,recovered_probes,consecutive_failures;
    uint32_t last_probe_ms,reason_counts[AMR_AGENT_EXIT_COUNT];
    int32_t last_probe_code;
    bool online,have_first_disconnect;
    amr_agent_exit_snapshot_t first_disconnect,last_exit,last_disconnect;
    /* Across sessions until MCU reset; consecutive streaks reset on connect.
     * Append to preserve existing field offsets for diagnostic tooling. */
    uint32_t publish_failures[AMR_AGENT_STATE_TOPIC_COUNT];
    uint32_t publish_recoveries[AMR_AGENT_STATE_TOPIC_COUNT];
    uint32_t publish_consecutive[AMR_AGENT_STATE_TOPIC_COUNT];
    int32_t publish_last_error[AMR_AGENT_STATE_TOPIC_COUNT];
} amr_agent_monitor_t;
/* MicroRosTask-only. Feed each actual publish result once, not skipped ticks.
 * Other Topics/probes never reset a Topic's streak. No delay or allocation. */
static inline bool amr_agent_state_publish_result(amr_agent_monitor_t *m,
    amr_agent_exit_t reason,bool success,int32_t code)
{
    if(reason<AMR_AGENT_EXIT_ODOM || reason>AMR_AGENT_EXIT_SYSTEM){return true;}
    const unsigned i=(unsigned)reason-(unsigned)AMR_AGENT_EXIT_ODOM;
    if(success){
        if(m->publish_consecutive[i]){++m->publish_recoveries[i];}
        m->publish_consecutive[i]=0;return false;
    }
    ++m->publish_failures[i];m->publish_last_error[i]=code;
    if(m->publish_consecutive[i]<AMR_AGENT_STATE_PUBLISH_FAILURE_LIMIT){
        ++m->publish_consecutive[i];
    }
    return m->publish_consecutive[i]>=AMR_AGENT_STATE_PUBLISH_FAILURE_LIMIT;
}
static inline bool amr_agent_probe_due(const amr_agent_monitor_t *m,uint32_t now)
{
    return (uint32_t)(now-m->last_probe_ms)>=
        (m->consecutive_failures?AMR_AGENT_PROBE_RETRY_MS:AMR_AGENT_PROBE_INTERVAL_MS);
}
/* One attempt per task-loop iteration, never a blocking three-attempt burst. */
static inline bool amr_agent_probe_result(amr_agent_monitor_t *m,bool success,
    int32_t code,uint32_t completed_at)
{
    ++m->probe_attempts;m->last_probe_ms=completed_at;m->last_probe_code=code;
    if(success){
        if(m->consecutive_failures){++m->recovered_probes;}
        m->consecutive_failures=0;return false;
    }
    ++m->probe_failures;
    if(m->consecutive_failures<AMR_AGENT_PROBE_FAILURE_LIMIT){++m->consecutive_failures;}
    return m->consecutive_failures>=AMR_AGENT_PROBE_FAILURE_LIMIT;
}
static inline void amr_agent_monitor_connected(amr_agent_monitor_t *m,uint32_t now)
{
    ++m->session_starts;m->online=true;m->consecutive_failures=0;m->last_probe_ms=now;
    for(unsigned i=0;i<AMR_AGENT_STATE_TOPIC_COUNT;i++){m->publish_consecutive[i]=0;}
}
static inline void amr_agent_monitor_exit(amr_agent_monitor_t *m,
    const amr_agent_exit_snapshot_t *snapshot)
{
    m->last_exit=*snapshot;
    if(snapshot->reason<AMR_AGENT_EXIT_COUNT){++m->reason_counts[snapshot->reason];}
    if(m->online){
        m->last_disconnect=*snapshot;
        ++m->disconnects;
        if(!m->have_first_disconnect){m->first_disconnect=*snapshot;m->have_first_disconnect=true;}
    }else{++m->init_failures;}
    m->online=false;
}
#endif
