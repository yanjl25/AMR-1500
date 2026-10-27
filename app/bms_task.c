#include "bms_task.h"
#include "bms_tcp.h"
#include "bms_client.h"
#include "bms_status.h"
#include "state_snapshot.h"

/* 全部工作区由设备任务独占，避免2KB任务栈承载大结构。 */
static bms_tcp_t s_tcp;
static bms_link_t s_link;
static bms_client_t s_client;
static bms_client_config_t s_config;
static bms_client_status_t s_status;
static state_bms_t s_snapshot;
static bool s_initialized;

#if defined(AMR_ENABLE_SOC_BENCH) && AMR_ENABLE_SOC_BENCH
/* Dedicated commissioning mailbox: debugger writes ONLY request fields, seq
 * last. Never write safety latches, sensor validity or hardware output memory.
 * The only permitted override is min(real SOC, cap); it cannot hide low SOC. */
static volatile struct {
    uint32_t seq, cap_permille, lease_ms;
} s_soc_bench_request;
static struct {
    uint32_t applied_seq, rejected_seq, active, cap_permille;
    uint32_t started_at, lease_us, real_soc, effective_soc;
} s_soc_bench_status;

static void soc_bench_apply(amr_time_us_t now)
{
    const uint32_t seq = s_soc_bench_request.seq;
    const uint32_t cap = s_soc_bench_request.cap_permille;
    const uint32_t lease = s_soc_bench_request.lease_ms;
    if (seq != 0u && seq == s_soc_bench_request.seq &&
        seq != s_soc_bench_status.applied_seq && seq != s_soc_bench_status.rejected_seq) {
        if ((cap == 50u || cap == 51u || cap == 1000u) && lease > 0u && lease <= 600000u) {
            s_soc_bench_status.applied_seq = seq;
            s_soc_bench_status.cap_permille = cap;
            s_soc_bench_status.started_at = now;
            s_soc_bench_status.lease_us = lease * 1000u;
            s_soc_bench_status.active = cap != 1000u;
        } else {
            s_soc_bench_status.rejected_seq = seq;
        }
    }
    if (s_soc_bench_status.active &&
        amr_time_diff(now, s_soc_bench_status.started_at) >= s_soc_bench_status.lease_us) {
        s_soc_bench_status.active = 0u;
    }
    s_soc_bench_status.real_soc = s_snapshot.soc_permille;
    if (s_soc_bench_status.active && s_snapshot.soc_permille > s_soc_bench_status.cap_permille) {
        s_snapshot.soc_permille = (uint16_t)s_soc_bench_status.cap_permille;
    }
    s_soc_bench_status.effective_soc = s_snapshot.soc_permille;
}
#endif

void amr_bms_task_step(amr_time_us_t now)
{
    if (!s_initialized) {
        amr_bms_client_defaults(&s_config);
        if (amr_bms_tcp_init(&s_tcp, AMR_BMS_TCP_IP, AMR_BMS_TCP_PORT, &s_link) != AMR_OK) { return; }
        if (amr_bms_client_init(&s_client, &s_link, &s_config, now) != AMR_OK) { return; }
        s_initialized = true;
    }
    amr_bms_client_step(&s_client, now);
    amr_bms_client_read(&s_client, now, &s_status);
    amr_bms_status_snapshot(&s_status, &s_config, &s_snapshot);
#if defined(AMR_ENABLE_SOC_BENCH) && AMR_ENABLE_SOC_BENCH
    soc_bench_apply(now);
#endif
    state_snapshot_set_bms(&s_snapshot);
}
