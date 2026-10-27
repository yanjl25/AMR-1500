#include "light_command.h"
#include "dmx_device.h"

void amr_light_command_reset_session(amr_light_command_state_t *state)
{
    if (state == NULL) { return; }
    state->last_seq = 0u;
    amr_dmx_clear_remote();
}

amr_rc_t amr_light_command_apply(amr_light_command_state_t *state,
                               const amr_light_command_t *c, amr_time_us_t now)
{
    amr_dmx_scene_t scene;
    amr_rc_t result;
    unsigned i;
    uint32_t delta;
    if (state == NULL || c == NULL) { return AMR_ERR_PARAM; }
    delta = c->seq - state->last_seq;
    if (c->seq == 0u || (state->last_seq != 0u && (delta == 0u || delta >= 0x80000000u)) ||
        c->prio >= (uint8_t)AMR_DMX_PRIO_SAFETY || c->operation > AMR_LIGHT_CLEAR) {
        state->rejected++; return AMR_ERR_PARAM;
    }
    if (c->operation == AMR_LIGHT_CLEAR) {
        result = amr_dmx_clear((amr_dmx_priority_t)c->prio);
    } else {
        if (c->valid_for_ms < 100u || c->valid_for_ms > 10000u) {
            state->rejected++; return AMR_ERR_PARAM;
        }
        /* 先验证全部灯位，禁止部分更新。ON/OFF忽略频率并归一为0。 */
        for (i = 0u; i < AMR_DMX_LAMPS; i++) {
            if (c->mode[i] > (uint8_t)AMR_DMX_MODE_BLINK ||
                (c->mode[i] >= (uint8_t)AMR_DMX_MODE_BREATH &&
                 (c->freq_hz[i] == 0u || c->freq_hz[i] > 10u))) {
                state->rejected++; return AMR_ERR_PARAM;
            }
        }
        amr_dmx_scene_clear(&scene);
        for (i = 0u; i < AMR_DMX_LAMPS; i++) {
            amr_dmx_scene_set_lamp(&scene, i, c->rgb[3u*i], c->rgb[3u*i+1u], c->rgb[3u*i+2u],
                (amr_dmx_mode_t)c->mode[i],
                c->mode[i] >= (uint8_t)AMR_DMX_MODE_BREATH ? c->freq_hz[i] : 0u);
        }
        result = amr_dmx_submit_for((amr_dmx_priority_t)c->prio, &scene, now,
                                   c->valid_for_ms * 1000u);
    }
    if (result == AMR_OK) { state->last_seq = c->seq; state->accepted++; }
    else { state->rejected++; }
    return result;
}
