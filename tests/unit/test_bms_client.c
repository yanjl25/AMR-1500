#include "amr_test.h"
#include "bms_client.h"
#include "fixtures/bms_capture.h"
#include <string.h>

typedef struct {
    amr_rc_t connect_rc, send_rc, recv_rc;
    unsigned connect_calls, close_calls, send_calls, max_send;
    uint8_t tx[64], rx[255]; unsigned tx_n, rx_n, chunk;
    bool eof;
} fake_t;
static amr_rc_t connect_fake(void *ctx)
{ fake_t *f = ctx; ++f->connect_calls; return f->connect_rc; }
static amr_rc_t send_fake(void *ctx, const uint8_t *p, unsigned n, unsigned *sent)
{
    fake_t *f = ctx; ++f->send_calls; *sent = 0u;
    if (f->send_rc != AMR_OK) { return f->send_rc; }
    *sent = n > f->max_send ? f->max_send : n;
    memcpy(f->tx + f->tx_n, p, *sent); f->tx_n += *sent; return AMR_OK;
}
static amr_rc_t recv_fake(void *ctx, uint8_t *p, unsigned cap, unsigned *n)
{
    fake_t *f = ctx; *n = 0u;
    if (f->recv_rc != AMR_OK) { return f->recv_rc; }
    if (f->eof) { return AMR_OK; }
    if (f->rx_n == 0u) { return AMR_ERR_BUSY; }
    *n = f->rx_n < cap ? f->rx_n : cap;
    if (*n > f->chunk) { *n = f->chunk; }
    memcpy(p, f->rx, *n); f->rx_n -= *n; memmove(f->rx, f->rx + *n, f->rx_n);
    return AMR_OK;
}
static void close_fake(void *ctx)
{ fake_t *f = ctx; ++f->close_calls; f->rx_n = 0u; }
static bms_link_t link_for(fake_t *f)
{
    bms_link_t link = {f, connect_fake, send_fake, recv_fake, close_fake};
    return link;
}
static void setup(bms_client_t *s, fake_t *f, amr_time_us_t now)
{
    bms_client_config_t cfg; bms_link_t link;
    memset(f, 0, sizeof(*f)); f->max_send = 6u; f->chunk = 255u;
    link = link_for(f); amr_bms_client_defaults(&cfg);
    TEST_EQ(amr_bms_client_init(s, &link, &cfg, now), AMR_OK);
}
static void wait_request(bms_client_t *s, amr_time_us_t now)
{
    unsigned i;
    for (i = 0u; i < 10u && s->status.phase != BMS_WAIT; ++i) {
        amr_bms_client_step(s, now + i);
    }
    TEST_EQ(s->status.phase, BMS_WAIT);
}
static void reply(bms_client_t *s, fake_t *f, const uint8_t *p, unsigned n, amr_time_us_t now)
{
    memcpy(f->rx, p, n); f->rx_n = n; amr_bms_client_step(s, now);
}
void test_bms_client(void)
{
    bms_client_t s; fake_t f; bms_client_status_t v;
    bms_client_config_t cfg; bms_link_t link; amr_time_us_t t;

    TEST_BEGIN("BMS客户端：先基础后全量，保留温度来源与独立采样年龄");
    setup(&s, &f, 0u); wait_request(&s, 0u);
    TEST_EQ(s.expected, 0x11); TEST_EQ(f.tx_n, 6); TEST_EQ(f.tx[5], 0x58);
    reply(&s, &f, capture_11, sizeof(capture_11), 420000u);
    amr_bms_client_read(&s, 420000u, &v);
    TEST_CHECK(v.online && v.base_valid && !v.temperature_valid && !v.data_valid);
    TEST_EQ(v.base_stamp, 420000); TEST_EQ(v.base_age, 0); TEST_EQ(v.full_age, UINT32_MAX);
    wait_request(&s, s.next_poll); TEST_EQ(s.expected, 0x12);
    reply(&s, &f, capture_12, sizeof(capture_12), 1450000u);
    amr_bms_client_read(&s, 1500000u, &v);
    TEST_CHECK(v.data_valid); TEST_EQ(v.base.temp_max, 24000); TEST_EQ(v.full.mon.temp_max, 26000);
    TEST_EQ(v.base_age, 1080000); TEST_EQ(v.full_age, 50000);
    TEST_EQ(v.good_frames, 2); TEST_EQ(v.base.capacity_ah, 514);
    wait_request(&s, s.next_poll); TEST_EQ(s.expected, 0x11);
    reply(&s, &f, capture_11, sizeof(capture_11), 2450000u);
    TEST_EQ(s.status.full_stamp, 1450000); TEST_EQ(s.status.full.mon.temp_max, 26000);
    amr_bms_client_read(&s, 5450000u, &v);
    TEST_CHECK(!v.base_valid && !v.data_valid && !v.online);
    TEST_EQ(v.base.pack_mv, 49600); /* 过期仍保留最后读数 */
    amr_bms_client_read(&s, 11450000u, &v); TEST_CHECK(!v.temperature_valid);

    TEST_BEGIN("短发送/BUSY与半包：只完成一条请求，不重复发送已交付字节");
    setup(&s, &f, 0u); f.max_send = 2u;
    wait_request(&s, 0u); TEST_EQ(f.send_calls, 3); TEST_EQ(f.tx_n, 6);
    f.chunk = 10u; reply(&s, &f, capture_11, sizeof(capture_11), 400000u);
    TEST_EQ(s.status.good_frames, 0); TEST_EQ(s.status.phase, BMS_WAIT);
    amr_bms_client_step(&s, 410000u); TEST_EQ(s.status.good_frames, 0);
    amr_bms_client_step(&s, 420000u); TEST_EQ(s.status.good_frames, 1);
    amr_bms_client_step(&s, 430000u); TEST_EQ(f.tx_n, 6);

    TEST_BEGIN("请求超时清空半包并关闭连接，重连必须从基础监测开始");
    wait_request(&s, s.next_poll); TEST_EQ(s.expected, 0x12);
    reply(&s, &f, capture_12, 10u, s.request_start + 400000u);
    t = s.deadline; amr_bms_client_step(&s, t);
    TEST_EQ(s.status.timeouts, 1); TEST_EQ(f.close_calls, 1); TEST_EQ(s.stream.used, 0);
    TEST_CHECK(s.status.online && !s.status.transport_connected);
    TEST_EQ(s.status.offline_events,0);
    amr_bms_client_step(&s, t + 499999u); TEST_EQ(s.status.phase, BMS_RETRY);
    f.chunk = 255u; wait_request(&s, t + 500000u); TEST_EQ(s.expected, 0x11);
    reply(&s, &f, capture_11, sizeof(capture_11), t + 900000u);
    TEST_EQ(s.status.consecutive_failures, 0); TEST_EQ(s.retry_delay, 500000);
    TEST_EQ(s.status.last_failure_error,AMR_ERR_TIMEOUT);
    TEST_CHECK(s.status.transport_connected && s.status.online);
    amr_bms_client_read(&s,s.last_good+2999999u,&v);TEST_CHECK(v.online);
    amr_bms_client_read(&s,s.last_good+3000000u,&v);
    TEST_CHECK(!v.online);TEST_EQ(v.offline_events,1);
    amr_bms_client_read(&s,s.last_good+3000001u,&v);TEST_EQ(v.offline_events,1);

    TEST_BEGIN("Single failed transaction preserves fresh complete data; TTL defines offline");
    setup(&s,&f,0);wait_request(&s,0);
    reply(&s,&f,capture_11,sizeof(capture_11),420000);
    wait_request(&s,s.next_poll);
    reply(&s,&f,capture_12,sizeof(capture_12),1450000);
    wait_request(&s,s.next_poll);t=s.deadline;amr_bms_client_step(&s,t);
    amr_bms_client_read(&s,t,&v);
    TEST_CHECK(v.online && v.data_valid && !v.transport_connected);
    TEST_EQ(v.failures,1);TEST_EQ(v.offline_events,0);
    amr_bms_client_read(&s,4450000,&v);TEST_CHECK(!v.online);
    TEST_EQ(v.offline_events,1);

    TEST_BEGIN("连接一直BUSY有期限；发送BUSY有期限；退避上限");
    setup(&s, &f, 0u); f.connect_rc = AMR_ERR_BUSY;
    amr_bms_client_step(&s, 0u); amr_bms_client_step(&s, 10u);
    TEST_EQ(s.status.phase, BMS_CONNECT); amr_bms_client_step(&s, 3000000u);
    TEST_EQ(s.status.timeouts, 1); TEST_EQ(s.retry_delay, 1000000);
    f.connect_rc = AMR_ERR_IO;
    for (t = 0u; t < 5u; ++t) {
        amr_time_us_t at = s.deadline;
        amr_bms_client_step(&s, at); amr_bms_client_step(&s, at + 1u);
    }
    TEST_EQ(s.retry_delay, 5000000); TEST_EQ(s.status.consecutive_failures, 6);
    setup(&s, &f, 0u); f.send_rc = AMR_ERR_BUSY;
    amr_bms_client_step(&s, 0u); amr_bms_client_step(&s, 1u); amr_bms_client_step(&s, 2u);
    amr_bms_client_step(&s, 3u); TEST_EQ(s.tx_sent, 0);
    amr_bms_client_step(&s, s.deadline); TEST_EQ(s.status.timeouts, 1);

    TEST_BEGIN("错功能、重复回应尾部、EOF、坏校验：不能更新有效快照");
    setup(&s, &f, 0u); wait_request(&s, 0u);
    reply(&s, &f, capture_12, sizeof(capture_12), 400000u);
    TEST_EQ(s.status.wrong_functions, 1); TEST_CHECK(!s.status.have_base);
    setup(&s, &f, 0u); wait_request(&s, 0u);
    memcpy(f.rx, capture_11, sizeof(capture_11)); memcpy(f.rx + sizeof(capture_11), capture_11, sizeof(capture_11));
    f.rx_n = 2u * sizeof(capture_11); amr_bms_client_step(&s, 400000u);
    TEST_CHECK(!s.status.have_base); TEST_EQ(s.status.failures, 1);
    setup(&s, &f, 0u); wait_request(&s, 0u); f.eof = true;
    amr_bms_client_step(&s, 400000u); TEST_EQ(s.status.last_error, AMR_ERR_IO);
    setup(&s, &f, 0u); wait_request(&s, 0u);
    memcpy(f.rx, capture_11, sizeof(capture_11)); f.rx[26] ^= 1u; f.rx_n = sizeof(capture_11);
    amr_bms_client_step(&s, 400000u); TEST_CHECK(!s.status.have_base);
    TEST_CHECK(s.status.rejected_bytes > 0u); TEST_EQ(s.status.phase, BMS_WAIT);
    amr_bms_client_step(&s, s.deadline); TEST_EQ(s.status.timeouts, 1);

    TEST_BEGIN("到期回应拒绝；微秒时钟回绕仍正确；停用与非法配置");
    setup(&s, &f, UINT32_MAX - 200000u); wait_request(&s, UINT32_MAX - 200000u);
    reply(&s, &f, capture_11, sizeof(capture_11), 220000u);
    TEST_EQ(s.status.good_frames, 1); TEST_EQ(s.status.base_stamp, 220000);
    amr_bms_client_read(&s, 221000u, &v); TEST_CHECK(v.base_valid); TEST_EQ(v.base_age, 1000);
    amr_bms_client_stop(&s); TEST_EQ(f.close_calls, 1);
    amr_bms_client_step(&s, 222000u); TEST_EQ(f.connect_calls, 1);
    setup(&s, &f, 0u); wait_request(&s, 0u);
    reply(&s, &f, capture_11, sizeof(capture_11), s.deadline);
    TEST_EQ(s.status.timeouts, 1); TEST_CHECK(!s.status.have_base);
    link = link_for(&f); amr_bms_client_defaults(&cfg); cfg.request_timeout = 0u;
    TEST_EQ(amr_bms_client_init(&s, &link, &cfg, 0u), AMR_ERR_PARAM);
    amr_bms_client_defaults(&cfg); cfg.full_ttl = 0x80000000u;
    TEST_EQ(amr_bms_client_init(&s, &link, &cfg, 0u), AMR_ERR_PARAM);
    amr_bms_client_defaults(&cfg); link.recv = NULL;
    TEST_EQ(amr_bms_client_init(&s, &link, &cfg, 0u), AMR_ERR_PARAM);
}
