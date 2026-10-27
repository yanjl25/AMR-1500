#include "amr_test.h"
#include "bms_status.h"
#include "fixtures/bms_capture.h"
#include <string.h>

void test_bms_status(void)
{
    bms_client_status_t status = {0}; bms_client_config_t cfg;
    state_bms_t raw; bms_status_view_t view; state_snapshot_t snapshot;
    amr_bms_client_defaults(&cfg);
    TEST_BEGIN("BMS快照：初始化与未采样年龄哨兵");
    state_snapshot_init(); state_snapshot_read(&snapshot);
    amr_bms_status_view(&snapshot.bms, 100u, &view);
    TEST_CHECK(!view.data_valid && !view.bms_online && !view.temperature_valid);
    TEST_EQ(view.sample_age_ms, UINT32_MAX); TEST_EQ(view.temperature_age_ms, UINT32_MAX);

    TEST_BEGIN("基础采样可在线，但全量温度未到前整块无效");
    TEST_EQ(amr_bms_parse_mon2(capture_11, sizeof(capture_11), &status.base), AMR_OK);
    status.have_base = true; status.base_valid = true; status.online = true;
    status.base_stamp = 1000000u;
    amr_bms_status_snapshot(&status, &cfg, &raw); state_snapshot_set_bms(&raw);
    state_snapshot_read(&snapshot); amr_bms_status_view(&snapshot.bms, 1500000u, &view);
    TEST_CHECK(view.bms_online && !view.data_valid && !view.temperature_valid);
    TEST_EQ(view.sample_age_ms, 500); TEST_EQ(view.temperature_age_ms, UINT32_MAX);
    TEST_EQ(view.pack_mv, 49600); TEST_EQ(view.pack_ma, 400); TEST_EQ(view.soc_permille, 721);

    TEST_BEGIN("全量温度到达：26℃来自全量，不采用24℃简版汇总");
    TEST_EQ(amr_bms_parse_mon3(capture_12, sizeof(capture_12), &status.full), AMR_OK);
    status.have_full = true; status.full_stamp = 2000000u;
    status.temperature_valid = true; status.data_valid = true;
    amr_bms_status_snapshot(&status, &cfg, &raw); state_snapshot_set_bms(&raw);
    state_snapshot_read(&snapshot); amr_bms_status_view(&snapshot.bms, 2500000u, &view);
    TEST_CHECK(view.data_valid && view.temperature_valid && view.bms_online);
    TEST_EQ(view.temperature_mdegc, 26000); TEST_EQ(view.temperature_age_ms, 500);
    TEST_EQ(view.sample_age_ms, 1500);

    TEST_BEGIN("生产者停更：全局快照刷新不能让BMS读数重新变新");
    state_snapshot_refresh(5000000u, 100000u); state_snapshot_read(&snapshot);
    amr_bms_status_view(&snapshot.bms, 5000000u, &view);
    TEST_CHECK(!view.data_valid && !view.bms_online && view.temperature_valid);
    TEST_EQ(view.sample_age_ms, 4000); TEST_EQ(view.pack_mv, 49600);
    amr_bms_status_view(&snapshot.bms, 12000000u, &view);
    TEST_CHECK(!view.temperature_valid && !view.data_valid);
    TEST_EQ(view.temperature_age_ms, 10000);

    TEST_BEGIN("基础新帧不能恢复过期温度；在线与完整数据有效分开");
    status.base_stamp = 12500000u; amr_bms_status_snapshot(&status, &cfg, &raw);
    amr_bms_status_view(&raw, 12600000u, &view);
    TEST_CHECK(view.bms_online && !view.temperature_valid && !view.data_valid);
    TEST_EQ(view.sample_age_ms, 100); TEST_EQ(view.temperature_age_ms, 10600);
    status.online = false; status.data_valid = false;
    amr_bms_status_snapshot(&status, &cfg, &raw); amr_bms_status_view(&raw, 12600000u, &view);
    TEST_CHECK(!view.bms_online && !view.data_valid);

    TEST_BEGIN("零时间戳是合法采样；跨微秒回绕与无温感回应");
    status.base_stamp = UINT32_MAX - 499u; status.full_stamp = 0u;
    status.online = true; status.data_valid = true;
    amr_bms_status_snapshot(&status, &cfg, &raw); amr_bms_status_view(&raw, 1000u, &view);
    TEST_CHECK(view.data_valid); TEST_EQ(view.sample_age_ms, 1); TEST_EQ(view.temperature_age_ms, 1);
    status.full.cell_temp_valid = false; status.full_stamp = 3500000u;
    status.base_stamp = 0u; status.temperature_valid = false; status.data_valid = false;
    amr_bms_status_snapshot(&status, &cfg, &raw); amr_bms_status_view(&raw, 3600000u, &view);
    TEST_CHECK(view.bms_online && !view.temperature_valid && !view.data_valid);
    TEST_EQ(view.temperature_age_ms, UINT32_MAX);

    TEST_BEGIN("NULL/无TTL输入安全；快照重置清空新字段");
    TEST_CHECK(!amr_bms_charging_inhibit(NULL,0));
    raw=(state_bms_t){.have_sample=true,.sample_stamp=0,.sample_ttl=3000000,.charging=true};
    TEST_CHECK(amr_bms_charging_inhibit(&raw,0));
    TEST_CHECK(amr_bms_charging_inhibit(&raw,2999999));
    TEST_CHECK(!amr_bms_charging_inhibit(&raw,3000000));
    raw.charging=false;raw.pack_ma=-1;TEST_CHECK(amr_bms_charging_inhibit(&raw,100));
    raw.have_sample=false;TEST_CHECK(!amr_bms_charging_inhibit(&raw,100));
    amr_bms_status_snapshot(NULL, &cfg, &raw); TEST_CHECK(!raw.have_sample);
    amr_bms_status_view(NULL, 0u, &view); TEST_EQ(view.sample_age_ms, UINT32_MAX);
    state_snapshot_init(); state_snapshot_read(&snapshot);
    TEST_EQ(snapshot.bms.sample_stamp, 0); TEST_EQ(snapshot.bms.temperature_ttl, 0);
    TEST_CHECK(!snapshot.bms.have_monitor);
    status.base_stamp = 0u; cfg.base_ttl = 0u;
    amr_bms_status_snapshot(&status, &cfg, &raw); amr_bms_status_view(&raw, 0u, &view);
    TEST_CHECK(!view.bms_online && !view.data_valid);
    amr_bms_status_snapshot(&status, &cfg, NULL); amr_bms_status_view(&raw, 0u, NULL);
}
