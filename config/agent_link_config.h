#ifndef AMR_AGENT_LINK_CONFIG_H
#define AMR_AGENT_LINK_CONFIG_H
/* Local monotonic milliseconds; command freshness remains independent. */
#define AMR_AGENT_PROBE_INTERVAL_MS 1000u
#define AMR_AGENT_PROBE_RETRY_MS 50u
#define AMR_AGENT_PROBE_TIMEOUT_MS 50
#define AMR_AGENT_PROBE_FAILURE_LIMIT 3u
/* Per state Topic, counted at normal scheduled publishes; success clears it. */
#define AMR_AGENT_STATE_PUBLISH_FAILURE_LIMIT 3u
#endif
