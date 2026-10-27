#include "bms_client.h"
#include <string.h>

void amr_bms_client_defaults(bms_client_config_t *c)
{
    if (c == NULL) { return; }
    c->connect_timeout = 3000000u; c->request_timeout = 1000000u;
    c->poll_period = 1000000u; c->full_period = 5000000u;
    c->base_ttl = 3000000u; c->full_ttl = 10000000u;
    c->retry_min = 500000u; c->retry_max = 5000000u;
}
static bool duration_ok(amr_time_us_t t) { return t > 0u && t < 0x80000000u; }
amr_rc_t amr_bms_client_init(bms_client_t *s, const bms_link_t *link,
                             const bms_client_config_t *c, amr_time_us_t now)
{
    if (s == NULL || link == NULL || c == NULL || link->connect == NULL ||
        link->send == NULL || link->recv == NULL || link->close == NULL ||
        !duration_ok(c->connect_timeout) || !duration_ok(c->request_timeout) ||
        !duration_ok(c->poll_period) || !duration_ok(c->full_period) ||
        !duration_ok(c->base_ttl) || !duration_ok(c->full_ttl) ||
        !duration_ok(c->retry_min) || !duration_ok(c->retry_max) || c->retry_min > c->retry_max) {
        return AMR_ERR_PARAM;
    }
    memset(s, 0, sizeof(*s)); s->link = *link; s->config = *c;
    s->status.phase = BMS_RETRY; s->deadline = now; s->retry_delay = c->retry_min;
    return AMR_OK;
}
static void freshness(bms_client_t *s, amr_time_us_t now)
{
    bms_client_status_t *v = &s->status;
    v->base_age = v->have_base ? amr_time_diff(now, v->base_stamp) : UINT32_MAX;
    v->full_age = v->have_full ? amr_time_diff(now, v->full_stamp) : UINT32_MAX;
    /* 有效性到期后锁为false；仅新样本可重新置位，避免时钟整圈回绕后复活。 */
    if (v->base_age >= s->config.base_ttl) { v->base_valid = false; }
    if (v->full_age >= s->config.full_ttl) { v->temperature_valid = false; }
    if (amr_time_diff(now, s->last_good) >= s->config.base_ttl && v->online) {
        v->online = false;++v->offline_events;v->last_offline_at=now;
    }
    v->data_valid = v->online && v->base_valid && v->temperature_valid;
}
static void fail(bms_client_t *s, amr_time_us_t now, amr_rc_t error)
{
    s->link.close(s->link.ctx); amr_bms_stream_reset(&s->stream);
    ++s->status.failures; ++s->status.consecutive_failures;
    if (error == AMR_ERR_TIMEOUT) { ++s->status.timeouts; }
    /* Failed transaction does not invalidate the still-fresh last good sample. */
    s->status.last_error = s->status.last_failure_error = error;
    s->status.last_failure_at=now;s->status.transport_connected=false;
    s->status.phase = BMS_RETRY; s->deadline = now + s->retry_delay;
    if (s->retry_delay < s->config.retry_max) {
        s->retry_delay = s->retry_delay > s->config.retry_max / 2u ?
                         s->config.retry_max : s->retry_delay * 2u;
    }
}
static void start_request(bms_client_t *s, amr_time_us_t now)
{
    bool full = s->status.have_base && amr_time_reached(now, s->next_full) && !s->last_was_full;
    s->expected = full ? AMR_BMS_FUN_MON3 : AMR_BMS_FUN_MON2;
    s->tx_len = amr_bms_build_req(s->expected, s->tx, sizeof(s->tx));
    s->tx_sent = 0u; amr_bms_stream_reset(&s->stream);
    s->request_start = now; s->deadline = now + s->config.request_timeout;
    s->full_requested = full; s->status.phase = BMS_SEND;
}
void amr_bms_client_step(bms_client_t *s, amr_time_us_t now)
{
    unsigned n = 0u, i, len = 0u; amr_rc_t rc;
    if (s == NULL || s->link.connect == NULL) { return; }
    freshness(s, now);
    switch (s->status.phase) {
    case BMS_RETRY:
        if (!amr_time_reached(now, s->deadline)) { break; }
        s->status.phase = BMS_CONNECT; s->deadline = now + s->config.connect_timeout;
        break;
    case BMS_CONNECT:
        if (amr_time_reached(now, s->deadline)) { fail(s, now, AMR_ERR_TIMEOUT); break; }
        rc = s->link.connect(s->link.ctx);
        if (rc == AMR_OK) {
            s->status.transport_connected=true;
            s->status.phase = BMS_IDLE; s->next_poll = now;
            s->next_full = now; s->last_was_full = true; /* 每次重连先刷新基础监测 */
        } else if (rc != AMR_ERR_BUSY) { fail(s, now, rc); }
        break;
    case BMS_IDLE:
        /* 事务结束后禁止把旧/重复帧当成下一请求的回应。 */
        rc = s->link.recv(s->link.ctx, s->rx, sizeof(s->rx), &n);
        if (rc != AMR_ERR_BUSY) { fail(s, now, AMR_ERR_IO); break; }
        if (amr_time_reached(now, s->next_poll)) { start_request(s, now); }
        break;
    case BMS_SEND:
        if (amr_time_reached(now, s->deadline)) { fail(s, now, AMR_ERR_TIMEOUT); break; }
        rc = s->link.send(s->link.ctx, s->tx + s->tx_sent, s->tx_len - s->tx_sent, &n);
        if (rc == AMR_ERR_BUSY) { break; }
        if (rc != AMR_OK || n == 0u || n > s->tx_len - s->tx_sent) { fail(s, now, AMR_ERR_IO); break; }
        s->tx_sent += n;
        if (s->tx_sent == s->tx_len) {
            s->status.phase = BMS_WAIT; s->deadline = now + s->config.request_timeout;
        }
        break;
    case BMS_WAIT:
        if (amr_time_reached(now, s->deadline)) { fail(s, now, AMR_ERR_TIMEOUT); break; }
        rc = s->link.recv(s->link.ctx, s->rx, sizeof(s->rx), &n);
        if (rc == AMR_ERR_BUSY) { break; }
        if (rc != AMR_OK || n == 0u || n > sizeof(s->rx)) { fail(s, now, AMR_ERR_IO); break; }
        for (i = 0u; i < n; ++i) {
            uint32_t rejected = s->stream.rejected_bytes;
            bool ready = amr_bms_stream_feed(&s->stream, s->rx[i], s->frame, &len);
            s->status.rejected_bytes += s->stream.rejected_bytes - rejected;
            if (!ready) { continue; }
            if (s->frame[4] != s->expected && s->frame[4] != 0u) {
                ++s->status.wrong_functions; fail(s, now, AMR_ERR_PARAM); return;
            }
            if (i + 1u != n) { fail(s, now, AMR_ERR_PARAM); return; } /* 未请求的尾部数据 */
            if (s->full_requested) {
                bms_full_t v;
                rc = amr_bms_parse_mon3(s->frame, len, &v);
                if (rc == AMR_OK && v.cell_count != 15u) { rc = AMR_ERR_RANGE; }
                if (rc == AMR_OK) {
                    s->status.full = v; s->status.have_full = true; s->status.full_stamp = now;
                    s->status.temperature_valid = v.cell_temp_valid;
                }
            } else {
                bms_mon_t v;
                rc = amr_bms_parse_mon2(s->frame, len, &v);
                if (rc == AMR_OK) {
                    s->status.base = v; s->status.have_base = true; s->status.base_stamp = now;
                    s->status.base_valid = true;
                }
            }
            if (rc != AMR_OK) { ++s->status.bad_frames; fail(s, now, rc); return; }
            ++s->status.good_frames; s->status.consecutive_failures = 0u;
            s->status.last_error = AMR_OK; s->status.online = true; s->last_good = now;
            s->status.last_success_at=now;
            s->retry_delay = s->config.retry_min;
            s->status.last_response_time = amr_time_diff(now, s->request_start);
            s->last_was_full = s->full_requested;
            if (s->full_requested) { s->next_full = now + s->config.full_period; }
            s->next_poll = s->request_start + s->config.poll_period;
            if (amr_time_reached(now, s->next_poll)) { s->next_poll = now + 100000u; }
            s->status.phase = BMS_IDLE; freshness(s, now); return;
        }
        break;
    }
}
void amr_bms_client_read(bms_client_t *s, amr_time_us_t now, bms_client_status_t *out)
{
    if (s == NULL || out == NULL) { return; }
    freshness(s, now); *out = s->status;
}
void amr_bms_client_stop(bms_client_t *s)
{
    if (s == NULL || s->link.close == NULL) { return; }
    s->link.close(s->link.ctx); amr_bms_stream_reset(&s->stream);
    s->status.online = false; s->status.data_valid = false;
    s->status.transport_connected=false;
    s->link.connect = NULL;
}
