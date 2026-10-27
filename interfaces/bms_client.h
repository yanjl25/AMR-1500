#ifndef AMR_BMS_CLIENT_H
#define AMR_BMS_CLIENT_H
#include "bms_device.h"
#include "bms_link.h"

typedef enum { BMS_RETRY, BMS_CONNECT, BMS_IDLE, BMS_SEND, BMS_WAIT } bms_phase_t;
typedef struct {
    amr_time_us_t connect_timeout, request_timeout, poll_period, full_period;
    amr_time_us_t base_ttl, full_ttl, retry_min, retry_max;
} bms_client_config_t;

typedef struct {
    bool online, base_valid, temperature_valid, data_valid;
    bool transport_connected; /* TCP lifecycle, independent of valid recent BMS data */
    bool have_base, have_full;
    amr_time_us_t base_stamp, full_stamp, base_age, full_age;
    bms_mon_t base;
    bms_full_t full;
    uint32_t good_frames, failures, timeouts, bad_frames, rejected_bytes, wrong_functions;
    uint32_t consecutive_failures;
    uint32_t offline_events;
    amr_time_us_t last_failure_at,last_offline_at,last_success_at;
    amr_rc_t last_failure_error; /* retained across successful recovery */
    amr_time_us_t last_response_time;
    amr_rc_t last_error;
    bms_phase_t phase;
} bms_client_status_t;

/** 任务私有状态与工作缓冲，建议静态分配；没有内部锁。 */
typedef struct {
    bms_link_t link;
    bms_client_config_t config;
    bms_client_status_t status;
    bms_stream_t stream;
    uint8_t tx[AMR_BMS_REQ_MAX], rx[AMR_BMS_RSP_MAX], frame[AMR_BMS_RSP_MAX];
    unsigned tx_len, tx_sent;
    uint8_t expected;
    bool last_was_full, full_requested;
    amr_time_us_t deadline, next_poll, next_full, retry_delay, request_start, last_good;
} bms_client_t;

void amr_bms_client_defaults(bms_client_config_t *config);
amr_rc_t amr_bms_client_init(bms_client_t *client, const bms_link_t *link,
                             const bms_client_config_t *config, amr_time_us_t now);
/** 每次执行有界工作：一次连接检查/发送/最多255字节接收，不循环等待网络。 */
void amr_bms_client_step(bms_client_t *client, amr_time_us_t now);
/** 更新时效并复制状态。无样本时age=UINT32_MAX；数据过期保留最后读数。 */
void amr_bms_client_read(bms_client_t *client, amr_time_us_t now, bms_client_status_t *out);
void amr_bms_client_stop(bms_client_t *client);
#endif
