#ifndef AMR_MECHANISM_BOOT_H
#define AMR_MECHANISM_BOOT_H
#include "mechanism_action.h"
typedef enum {MB_INIT,MB_WAITING,MB_HOME_LIFT,MB_HOME_ROTATE,MB_READY,MB_FAULT} mechanism_boot_phase_t;
typedef struct {
    bool permitted,online,rearmed;
    uint32_t recovery_epoch;
    mechanism_action_status_t lift,rotate;
    bool lift_stopped,lift_holding,rotate_stopped,rotate_holding;
    bool lift_feedback_valid,rotate_feedback_valid;
    uint32_t lift_submission,rotate_submission;
    amr_rc_t lift_submission_rc,rotate_submission_rc;
} mechanism_boot_input_t;
typedef struct {
    mechanism_boot_phase_t phase;
    uint16_t reason;
    uint32_t recovery_epoch,request_id;
    amr_time_us_t requested_at;
    bool have_epoch,send_lift,send_rotate;
} mechanism_boot_t;
/* One owner, no globals or I/O. One request per phase/attempt. Link loss before
 * first HOME waits; after an attempt begins it faults until IN03 epoch changes.
 * Only fresh stopped+holding evidence and both references establish READY. */
void amr_mechanism_boot_init(mechanism_boot_t *ctx);
void amr_mechanism_boot_step(mechanism_boot_t *ctx,const mechanism_boot_input_t *input,amr_time_us_t now);
#endif
