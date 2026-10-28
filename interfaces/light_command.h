#ifndef AMR_LIGHT_COMMAND_H
#define AMR_LIGHT_COMMAND_H
#include "amr_types.h"

enum { AMR_LIGHT_SET = 0, AMR_LIGHT_CLEAR = 1 };
typedef struct {
    uint32_t seq;
    uint32_t valid_for_ms;
    uint8_t operation, prio;
    uint8_t rgb[12], mode[4], freq_hz[4];
} amr_light_command_t;
typedef struct {
    uint32_t last_seq;
    uint32_t accepted, rejected;
} amr_light_command_state_t;
/** 唯一调用者为主控通信任务；会话切换清除主控灯光并重置序号，保留安全层。 */
void amr_light_command_reset_session(amr_light_command_state_t *state);
/** 原子拒绝非法命令；SET要求100～10000ms，CLEAR仅清指定主控层。 */
amr_rc_t amr_light_command_apply(amr_light_command_state_t *state,
                               const amr_light_command_t *command, amr_time_us_t now);
#endif
