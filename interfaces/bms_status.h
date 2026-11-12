#ifndef AMR_BMS_STATUS_H
#define AMR_BMS_STATUS_H
#include "bms_client.h"
#include "state_snapshot.h"
/** ROS中立的发布数据，便于在主机测试源过期逻辑。 */
typedef struct {
    bool data_valid, bms_online, temperature_valid, charging;
    amr_mv_t pack_mv;
    amr_ma_t pack_ma;
    uint16_t soc_permille;
    amr_mdegc_t temperature_mdegc;
    uint32_t sample_age_ms, temperature_age_ms;
} bms_status_view_t;
void amr_bms_status_snapshot(const bms_client_status_t *status,
                              const bms_client_config_t *config, state_bms_t *out);
/** age=UINT32_MAX表示尚无样本；以发布时刻重新校验，不能依赖全局快照刷新。 */
void amr_bms_status_view(const state_bms_t *state, amr_time_us_t now, bms_status_view_t *out);
/** Fresh charging inhibits mechanisms/OTA admission, not chassis motion.
 * Missing BMS is telemetry. Historical function name retained for compatibility. */
bool amr_bms_charging_inhibit(const state_bms_t *state,amr_time_us_t now);
#endif
