/* 独立编译实际平台实现，验证硬件回绕与中断状态恢复，不运行运动单测。
 * cc -std=c99 -Wall -Wextra -Werror -Itests/platform/hal_stub
 *    tests/platform/test_hal_timebase.c -o build/test_hal_timebase
 */
#include <assert.h>
#include <stdio.h>
#include "../../platform/hal_timebase.c"

int main(void)
{
    uint32_t i, before;
    DWT->CYCCNT = 0xffff0000u;
    amr_hal_timebase_init();
    /* 首帧跨越 DWT 回绕，实际 2 ms，不能误报几十亿毫秒。 */
    DWT->CYCCNT += 336000u;
    assert(HAL_GetTick() == 2u);
    assert(mock_primask == 0u);
    /* 多次硬件回绕、毫秒以下余量和无周期增长。 */
    for (i = 0; i < 200000u; ++i) {
        DWT->CYCCNT += 84000u;
        assert(HAL_GetTick() == 2u + (i + 1u) / 2u);
        assert(HAL_GetTick() == 2u + (i + 1u) / 2u);
    }
    mock_primask = 1u;
    DWT->CYCCNT += 168000u;
    before = HAL_GetTick();
    assert(before == 100003u);
    assert(mock_primask == 1u);
    amr_hal_timebase_init(); /* 重复初始化不重置硬件和累计值。 */
    assert(HAL_GetTick() == before);
    assert(mock_primask == 1u);
    /* 毫秒累计自身的 2^32 回绕仍满足 HAL 差值约定。 */
    s_milliseconds = 0xfffffffeu;
    DWT->CYCCNT += 504000u;
    assert(HAL_GetTick() == 1u);
    assert((uint32_t)(HAL_GetTick() - 0xfffffffeu) == 3u);
    /* 启动时改频不会将已有毫秒值除以新频率而倒退。 */
    SystemCoreClock = 16000000u;
    assert(HAL_GetTick() == 1u);
    DWT->CYCCNT += 32000u;
    assert(HAL_GetTick() == 3u);
    CoreDebug->DEMCR = 0u; /* 模拟 pyOCD 断开时关闭 trace。 */
    DWT->CTRL = 0u;
    assert(HAL_GetTick() == 3u);
    assert((CoreDebug->DEMCR & CoreDebug_DEMCR_TRCENA_Msk) != 0u);
    assert((DWT->CTRL & DWT_CTRL_CYCCNTENA_Msk) != 0u);
    puts("PASS HAL timebase: DWT wrap, fractions, IRQ restore, reinit, ms wrap, clock transition");
    return 0;
}
