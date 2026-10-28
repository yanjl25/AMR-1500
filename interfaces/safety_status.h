#ifndef AMR_SAFETY_STATUS_H
#define AMR_SAFETY_STATUS_H
#include "state_snapshot.h"

/* 每1ms安全表决完成后调用，只汇总已有状态，不改变安全逻辑或输出。 */
void amr_safety_status_capture(uint16_t di_bits, uint16_t do_bits, bool io_valid,
                               amr_time_us_t now, state_safety_t *out);
/* 安全源最多允许100ms年龄，未采样、IO失败、时间倒退均无效。 */
bool amr_safety_status_valid(const state_safety_t *s, amr_time_us_t now);
#endif
