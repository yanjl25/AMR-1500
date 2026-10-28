/* Compile the already validated bench profile in a separate translation unit
 * so the RK profile can be compared without aliasing headers or pointers. */
#define AMR_LIFT_LIMIT_REFERENCE_BENCH 1
#define AMR_LIFT_HEIGHT_SPEED10_BENCH 1
#include "../../config/lift_height_commission_config.h"
const lift_runtime_config_t *rk_validated_lift_reference(void)
{
    return &amr_lift_config;
}
