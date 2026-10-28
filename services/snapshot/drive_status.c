#include "drive_status.h"
#include <limits.h>
#include <string.h>

static bool fresh(amr_time_us_t now, amr_time_us_t stamp, amr_time_us_t ttl)
{
    return amr_time_reached(now, stamp) && amr_time_diff(now, stamp) < ttl;
}

static bool feedback(const amr_motor_status_t *m, amr_time_us_t now,
                      int32_t *raw, amr_time_us_t *stamp)
{
    bool tpdo, sdo;
    if (m == NULL || !m->online ||
        !fresh(now, m->last_alive, AMR_MOTOR_ALIVE_TIMEOUT_US)) { return false; }
    tpdo = m->fb_seen && fresh(now, m->last_fb, 100000u);
    sdo = m->velocity_sdo_seen && fresh(now, m->last_velocity_sdo, 100000u);
    if (!tpdo && !sdo) { return false; }
    if (sdo && (!tpdo || amr_time_reached(m->last_velocity_sdo, m->last_fb))) {
        *raw = m->velocity_sdo;
        *stamp = m->last_velocity_sdo;
    } else {
        *raw = m->velocity;
        *stamp = m->last_fb;
    }
    return true;
}

/* 有界64位整数运算；极端参数溢出时明确失效，不产生截断的假速度。 */
static bool mul(uint64_t *value, uint64_t factor)
{
    if (factor != 0u && *value > (uint64_t)INT64_MAX / factor) { return false; }
    *value *= factor;
    return true;
}

static bool wheel_um_s(int32_t raw, unsigned side,
                        const amr_chassis_params_t *p, int64_t *out)
{
    int64_t signed_raw = (int64_t)raw * amr_chassis_side_sign(side);
    uint64_t num = (uint64_t)(signed_raw < 0 ? -signed_raw : signed_raw);
    uint64_t den = 60u * (uint64_t)AMR_CHASSIS_INC_PER_RPM * p->gear_num;
    if (!mul(&num, AMR_CHASSIS_TWO_PI_MILLI) ||
        !mul(&num, (uint64_t)p->wheel_radius) || !mul(&num, p->gear_den)) { return false; }
    num /= den;
    if (num > (uint64_t)INT32_MAX * 1000u) { return false; }
    *out = signed_raw < 0 ? -(int64_t)num : (int64_t)num;
    return true;
}

void amr_drive_status_capture(const amr_motor_status_t *left,
                              const amr_motor_status_t *right,
                              const amr_chassis_params_t *p,
                              amr_time_us_t now, state_drive_velocity_t *out)
{
    int64_t l, r, angular;
    int32_t left_raw, right_raw;
    amr_time_us_t left_stamp, right_stamp;
    if (out == NULL) { return; }
    memset(out, 0, sizeof(*out));
    out->sampled = true;
    out->stamp = now;
    if (p == NULL || !p->measured || p->wheel_radius <= 0 || p->track_width <= 0 ||
        p->gear_num == 0u || p->gear_den == 0u ||
        !feedback(left, now, &left_raw, &left_stamp) ||
        !feedback(right, now, &right_raw, &right_stamp)) { return; }
    if (!wheel_um_s(left_raw, AMR_CHASSIS_LEFT, p, &l) ||
        !wheel_um_s(right_raw, AMR_CHASSIS_RIGHT, p, &r)) { return; }
    angular = (r - l) / p->track_width;
    if (angular > INT32_MAX || angular < INT32_MIN) { return; }
    out->left = (int32_t)(l / 1000);
    out->right = (int32_t)(r / 1000);
    out->linear = (int32_t)((l + r) / 2000);
    out->angular = (int32_t)angular;
    out->left_stamp = left_stamp;
    out->right_stamp = right_stamp;
    out->converted = true;
}

bool amr_drive_status_valid(const state_drive_velocity_t *v, amr_time_us_t now)
{
    return v != NULL && v->sampled && v->converted &&
           fresh(now, v->stamp, 100000u) &&
           fresh(now, v->left_stamp, 100000u) && fresh(now, v->right_stamp, 100000u);
}
