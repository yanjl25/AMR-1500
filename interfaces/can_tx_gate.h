#ifndef AMR_CAN_TX_GATE_H
#define AMR_CAN_TX_GATE_H
#include "can_bus.h"
typedef struct {
    bool (*ready)(void);
    uint32_t (*free_slots)(void);
    amr_rc_t (*submit)(const amr_can_frame_t *frame);
    amr_time_us_t (*clock_us)(void);
} amr_can_tx_ops_t;
typedef struct {
    bool pair_pending;
    amr_time_us_t pair_at;
} amr_can_tx_gate_t;
/** 即时提交1或2帧。检查容量及HAL提交在同一短临界区内，不等待、不排队。 */
amr_can_tx_result_t amr_can_tx_submit(const amr_can_frame_t *frames, unsigned count,
                                    const amr_can_tx_ops_t *ops, amr_can_tx_gate_t *gate);
#endif
