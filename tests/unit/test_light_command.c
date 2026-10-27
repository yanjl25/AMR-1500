#include "amr_test.h"
#include "light_command.h"
#include "dmx_device.h"

void test_light_command(void)
{
    amr_light_command_state_t state = {0};
    amr_light_command_t c = {0};
    amr_dmx_scene_t got, safety;
    unsigned i;
    amr_dmx_reset();
    c.seq = 1u; c.valid_for_ms = 3000u; c.rgb[0] = 255u;
    for (i = 0u; i < 4u; i++) { c.mode[i] = AMR_DMX_MODE_ON; }
    TEST_BEGIN("灯光SET有效期边界，重复与乱序不续期");
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_OK);
    TEST_EQ(amr_light_command_apply(&state, &c, 1000000u), AMR_ERR_PARAM);
    c.seq = UINT32_MAX;
    TEST_EQ(amr_light_command_apply(&state, &c, 1000000u), AMR_ERR_PARAM);
    amr_dmx_expire(2999999u); amr_dmx_active_scene(&got);
    TEST_EQ(got.lamp[0].r, 255u);
    amr_dmx_expire(3000000u); amr_dmx_active_scene(&got);
    TEST_EQ(got.lamp[0].mode, AMR_DMX_MODE_OFF);
    amr_dmx_expire(0u); amr_dmx_active_scene(&got);
    TEST_EQ(got.lamp[0].mode, AMR_DMX_MODE_OFF);

    TEST_BEGIN("清充电层回退普通层，主控永远不能写/清SAFETY");
    c.seq = 2u; TEST_EQ(amr_light_command_apply(&state, &c, 100u), AMR_OK);
    c.seq = 3u; c.prio = 1u; c.rgb[1] = 255u;
    TEST_EQ(amr_light_command_apply(&state, &c, 200u), AMR_OK);
    amr_dmx_active_scene(&got); TEST_EQ(got.lamp[0].g, 255u);
    c.seq = 4u; c.prio = 0u; c.rgb[0] = 0u; c.rgb[1] = 0u; c.rgb[2] = 255u;
    TEST_EQ(amr_light_command_apply(&state, &c, 300u), AMR_OK);
    amr_dmx_active_scene(&got); TEST_EQ(got.lamp[0].g, 255u);
    c.seq = 5u; c.operation = AMR_LIGHT_CLEAR; c.prio = 1u;
    c.mode[3] = 99u; c.valid_for_ms = 0u; /* CLEAR忽略场景及TTL */
    TEST_EQ(amr_light_command_apply(&state, &c, 400u), AMR_OK);
    amr_dmx_active_scene(&got); TEST_EQ(got.lamp[0].b, 255u);
    amr_dmx_scene_set_all(&safety, 255u, 0u, 0u, AMR_DMX_MODE_BLINK, 2u);
    TEST_EQ(amr_dmx_submit(AMR_DMX_PRIO_SAFETY, &safety), AMR_OK);
    c.seq = 6u; c.prio = 2u;
    TEST_EQ(amr_light_command_apply(&state, &c, 500u), AMR_ERR_PARAM);
    c.operation = AMR_LIGHT_SET;
    TEST_EQ(amr_light_command_apply(&state, &c, 500u), AMR_ERR_PARAM);
    amr_light_command_reset_session(&state);
    amr_dmx_expire(10000000u); amr_dmx_active_scene(&got);
    TEST_EQ(got.lamp[0].mode, AMR_DMX_MODE_BLINK); TEST_EQ(got.lamp[0].r, 255u);
    amr_dmx_clear(AMR_DMX_PRIO_SAFETY); amr_dmx_active_scene(&got);
    TEST_EQ(got.lamp[0].mode, AMR_DMX_MODE_OFF); TEST_EQ(state.last_seq, 0u);

    TEST_BEGIN("非法末灯位整条拒绝，SET必须有有限TTL，闪烁频率1～10Hz");
    c.seq = 1u; c.prio = 0u; c.valid_for_ms = 3000u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_ERR_PARAM);
    c.mode[3] = AMR_DMX_MODE_ON; c.valid_for_ms = 0u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_ERR_PARAM);
    c.valid_for_ms = 99u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_ERR_PARAM);
    c.valid_for_ms = 10001u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_ERR_PARAM);
    c.valid_for_ms = 10000u; c.mode[3] = AMR_DMX_MODE_BLINK; c.freq_hz[3] = 0u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_ERR_PARAM);
    c.freq_hz[3] = 11u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_ERR_PARAM);
    c.freq_hz[3] = 10u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_OK);
    c.seq = 2u; c.operation = 99u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_ERR_PARAM);
    c.operation = AMR_LIGHT_SET; c.seq = 0u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_ERR_PARAM);
    TEST_EQ(state.last_seq, 1u);

    TEST_BEGIN("会话重建允许seq从1开始，序号和微秒回绕正常，低层超时不复活");
    amr_light_command_reset_session(&state);
    c.seq = UINT32_MAX; c.valid_for_ms = 100u;
    TEST_EQ(amr_light_command_apply(&state, &c, UINT32_MAX - 49999u), AMR_OK);
    c.seq = 1u;
    TEST_EQ(amr_light_command_apply(&state, &c, UINT32_MAX - 49999u), AMR_OK);
    amr_dmx_expire(49999u); amr_dmx_active_scene(&got);
    TEST_EQ(got.lamp[3].mode, AMR_DMX_MODE_BLINK);
    amr_dmx_expire(50000u); amr_dmx_active_scene(&got);
    TEST_EQ(got.lamp[3].mode, AMR_DMX_MODE_OFF);
    TEST_EQ(amr_dmx_submit_for(AMR_DMX_PRIO_SAFETY, &safety, 0u, 1000u), AMR_ERR_PARAM);
    TEST_EQ(amr_dmx_submit_for(AMR_DMX_PRIO_NORMAL, &safety, 0u, 0u), AMR_ERR_PARAM);
    TEST_EQ(amr_light_command_apply(NULL, &c, 0u), AMR_ERR_PARAM);
    TEST_EQ(amr_light_command_apply(&state, NULL, 0u), AMR_ERR_PARAM);
    amr_light_command_reset_session(NULL);
    TEST_BEGIN("高层覆盖时低层也会过期，刷新新序号延长租期");
    amr_light_command_reset_session(&state);
    c.operation = AMR_LIGHT_SET; c.prio = 0u; c.seq = 1u; c.valid_for_ms = 100u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_OK);
    c.prio = 1u; c.seq = 2u; c.valid_for_ms = 300u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_OK);
    amr_dmx_expire(100000u);
    c.operation = AMR_LIGHT_CLEAR; c.seq = 3u;
    TEST_EQ(amr_light_command_apply(&state, &c, 100000u), AMR_OK);
    amr_dmx_active_scene(&got); TEST_EQ(got.lamp[0].mode, AMR_DMX_MODE_OFF);
    c.operation = AMR_LIGHT_SET; c.prio = 0u; c.seq = 4u; c.valid_for_ms = 100u;
    TEST_EQ(amr_light_command_apply(&state, &c, 0u), AMR_OK);
    c.seq = 5u;
    TEST_EQ(amr_light_command_apply(&state, &c, 50000u), AMR_OK);
    amr_dmx_expire(100000u); amr_dmx_active_scene(&got);
    TEST_EQ(got.lamp[3].mode, AMR_DMX_MODE_BLINK);
    amr_dmx_expire(150000u); amr_dmx_active_scene(&got);
    TEST_EQ(got.lamp[3].mode, AMR_DMX_MODE_OFF);
    TEST_BEGIN("渲染tick早于并发新命令时间戳时，不错误判定过期");
    c.seq = 6u;
    TEST_EQ(amr_light_command_apply(&state, &c, 200000u), AMR_OK);
    amr_dmx_expire(199000u); amr_dmx_active_scene(&got);
    TEST_EQ(got.lamp[3].mode, AMR_DMX_MODE_BLINK);
    amr_dmx_reset();
}
