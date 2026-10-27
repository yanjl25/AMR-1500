#include "bms_status.h"
#include <string.h>
bool amr_bms_charging_inhibit(const state_bms_t *v,amr_time_us_t now)
{
    return v!=NULL && v->have_sample && v->sample_ttl>0u &&
        amr_time_reached(now,v->sample_stamp) &&
        amr_time_diff(now,v->sample_stamp)<v->sample_ttl &&
        (v->charging || v->pack_ma<0);
}
void amr_bms_status_snapshot(const bms_client_status_t *v,
                              const bms_client_config_t *c, state_bms_t *out)
{
    if (out == NULL) { return; }
    memset(out, 0, sizeof(*out));
    if (v == NULL || c == NULL) { return; }
    out->pack_mv = v->base.pack_mv; out->pack_ma = v->base.pack_ma;
    out->soc_permille = v->base.soc_permille; out->charging = v->base.charging;
    out->temp = v->full.mon.temp_max; /* 电芯最高温度；MOS温度仍独立保留在设备状态 */
    out->online = v->online; out->data_valid = v->data_valid;
    out->temperature_valid = v->temperature_valid;
    out->have_sample = v->have_base;
    out->have_temperature = v->have_full && v->full.cell_temp_valid;
    out->have_monitor = v->have_base || v->have_full;
    out->monitor_stamp = v->have_full && (!v->have_base || amr_time_reached(v->full_stamp, v->base_stamp))
        ? v->full_stamp : v->base_stamp;
    out->sample_stamp = v->base_stamp; out->temperature_stamp = v->full_stamp;
    out->sample_ttl = c->base_ttl; out->temperature_ttl = c->full_ttl;
}
void amr_bms_status_view(const state_bms_t *v, amr_time_us_t now, bms_status_view_t *out)
{
    amr_time_us_t base_age, temp_age;
    bool base_fresh, temp_fresh, monitor_fresh;
    if (out == NULL) { return; }
    memset(out, 0, sizeof(*out));
    out->sample_age_ms = UINT32_MAX; out->temperature_age_ms = UINT32_MAX;
    if (v == NULL) { return; }
    base_age = v->have_sample ? amr_time_diff(now, v->sample_stamp) : UINT32_MAX;
    temp_age = v->have_temperature ? amr_time_diff(now, v->temperature_stamp) : UINT32_MAX;
    base_fresh = v->have_sample && v->sample_ttl != 0u && base_age < v->sample_ttl;
    temp_fresh = v->have_temperature && v->temperature_ttl != 0u && temp_age < v->temperature_ttl;
    monitor_fresh = v->have_monitor && v->sample_ttl != 0u &&
                    amr_time_diff(now, v->monitor_stamp) < v->sample_ttl;
    out->pack_mv = v->pack_mv; out->pack_ma = v->pack_ma;
    out->soc_permille = v->soc_permille; out->temperature_mdegc = v->temp;
    out->charging = v->charging;
    if (v->have_sample) { out->sample_age_ms = base_age / 1000u; }
    if (v->have_temperature) { out->temperature_age_ms = temp_age / 1000u; }
    out->bms_online = v->online && monitor_fresh;
    out->temperature_valid = v->temperature_valid && temp_fresh;
    out->data_valid = v->data_valid && out->bms_online && base_fresh && out->temperature_valid;
}
