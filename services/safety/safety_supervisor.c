/**
 * @file    safety_supervisor.c
 * @brief   安全表决与故障锁存实现（纯 C，可在 PC 上单测）。
 *
 * 本文件**不得**包含 FreeRTOS / HAL / LwIP 头（见 firmware/CMakeLists.txt
 * 对 amr_core 的约束）。分级语义与设计理由见 interfaces/safety_supervisor.h。
 */
#include "safety_supervisor.h"

#include "critical.h"

/* ------------------------------------------------------------------ */
/* 分级表 —— 两条规则的全部内容都在这里                                 */
/*                                                                     */
/* 做成表而不是散在 if 里，是为了让"哪一类输入属于哪一级"一眼可查、       */
/* 可被单测遍历核对。安全逻辑最怕的就是某一路被漏掉或错分级，            */
/* 而漏掉的表现是"那一路失效但没人发现"。                               */
/* ------------------------------------------------------------------ */

/** 锁存组：触发后置位并保持，直到 amr_safety_clear() 授权清除。 */
static const amr_safety_src_t k_latching[] = {
    AMR_SSRC_ESTOP,
    AMR_SSRC_BUMPER_FRONT,
    AMR_SSRC_BUMPER_REAR,
};

/** 方向组：只禁止对应方向，机构离开该位置即自动恢复。 */
static const struct {
    amr_safety_src_t src;
    amr_move_dir_t   dir;
} k_directional[] = {
    { AMR_SSRC_LIMIT_LIFT_UP,   AMR_MOVE_LIFT_UP   },
    { AMR_SSRC_LIMIT_LIFT_DOWN, AMR_MOVE_LIFT_DOWN },
    { AMR_SSRC_LIMIT_ARM_CW,    AMR_MOVE_ARM_CW    },
    { AMR_SSRC_LIMIT_ARM_CCW,   AMR_MOVE_ARM_CCW   },
};

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

static bool           s_active[AMR_SSRC_COUNT];
static fault_bitmap_t s_latched;     /**< 已锁存的故障位            */
static uint32_t       s_dir_block;   /**< bit(amr_move_dir_t) 禁止   */
static bool           s_have_input;  /**< 是否至少收到过一次表决     */
static bool           s_bms_required, s_bms_online;
static uint32_t       s_fault_generation;

static void fault_event(void)
{
    if (++s_fault_generation == 0u) { ++s_fault_generation; }
}

/* ------------------------------------------------------------------ */
/* 映射                                                                */
/* ------------------------------------------------------------------ */

/** 单个逻辑信号对应的故障位；限位类没有"故障"语义，返回 0。 */
static fault_bitmap_t src_fault_bit(amr_safety_src_t s)
{
    switch (s) {
        case AMR_SSRC_ESTOP:        return FAULT_BIT_ESTOP;
        case AMR_SSRC_BUMPER_FRONT: return FAULT_BIT_BUMPER_FRONT;
        case AMR_SSRC_BUMPER_REAR:  return FAULT_BIT_BUMPER_REAR;
        default:
            /* 限位是**互锁**不是故障：它只说明"该方向到位置了"，
               不是异常事件。当前状态由 src_active()/dir_allowed() 查询，
               不进故障位域 —— 否则 fault_manager 会把正常到限误报成故障。 */
            return FAULT_BIT_NONE;
    }
}

/* ------------------------------------------------------------------ */
/* 初始化                                                              */
/* ------------------------------------------------------------------ */

void amr_safety_init(void)
{
    unsigned i;

    amr_critical_enter();

    for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
        s_active[i] = false;
    }
    s_latched    = FAULT_BIT_NONE;
    s_dir_block  = 0u;
    s_have_input = false;
    s_bms_required = false; /* Builds without a BMS transport retain DI-only behavior. */
    s_bms_online = true;
    s_fault_generation = 0u;

    amr_critical_exit();
}

void amr_safety_require_bms(bool required)
{
    amr_critical_enter();
    s_bms_required = required;
    s_bms_online = !required;
    amr_critical_exit();
}

void amr_safety_update_bms_online(bool online)
{
    amr_critical_enter();
    if (s_bms_required) {
        /* Telemetry only: never create a communication fault latch. */
        s_bms_online = online;
    }
    amr_critical_exit();
}

uint32_t amr_safety_fault_generation(void)
{
    uint32_t generation;
    amr_critical_enter(); generation = s_fault_generation; amr_critical_exit();
    return generation;
}

bool amr_safety_bms_motion_allowed(void)
{
    return true; /* compatibility API: BMS communication does not gate motion */
}
bool amr_safety_bms_online(void)
{bool online;amr_critical_enter();online=!s_bms_required || s_bms_online;amr_critical_exit();return online;}

/* ------------------------------------------------------------------ */
/* 表决                                                                */
/* ------------------------------------------------------------------ */

amr_rc_t amr_safety_update(const bool *active)
{
    unsigned i;

    if (active == NULL) {
        return AMR_ERR_PARAM;
    }

    amr_critical_enter();

    for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
        if (active[i] && !s_active[i] && src_fault_bit((amr_safety_src_t)i) != 0u) {
            fault_event();
        }
        s_active[i] = active[i];
    }

    /* ---- 锁存组：只置不清 ----
       这里**不做**"信号消失就复位"，那正是锁存要防的事：
       一次急停被松开，不代表刚才没发生过危险。 */
    for (i = 0u; i < (sizeof(k_latching) / sizeof(k_latching[0])); i++) {
        if (s_active[k_latching[i]]) {
            s_latched |= src_fault_bit(k_latching[i]);
        }
    }

    /* ---- 方向组：每周期重算，不累加 ----
       限位必须能自行解除：机构走开、信号消失，这一方向就该重新放行。
       若也写成只置不清，举升到顶之后就永远下不来了。 */
    s_dir_block = 0u;
    for (i = 0u; i < (sizeof(k_directional) / sizeof(k_directional[0])); i++) {
        if (s_active[k_directional[i].src]) {
            s_dir_block |= (1u << (unsigned)k_directional[i].dir);
        }
    }

    s_have_input = true;

    amr_critical_exit();

    return AMR_OK;
}

/* ------------------------------------------------------------------ */
/* 查询                                                                */
/* ------------------------------------------------------------------ */

bool amr_safety_motion_enabled(void)
{
    bool enabled;

    amr_critical_enter();
    /* s_have_input 这一项是安全关键：上电后尚未读到任何输入时**不允许运动**。
       理由与一级看门狗一致（"还没上报"≠"健康"）：本工程 IWDG 时限是秒级，
       而 SafetyTask 1ms 就会完成首次表决，所以不需要额外的启动宽限期。 */
    enabled = s_have_input && (s_latched == FAULT_BIT_NONE);
    amr_critical_exit();

    return enabled;
}

void amr_safety_soft_estop(void)
{
    amr_critical_enter();
    s_latched |= FAULT_BIT_SOFT_ESTOP;
    /* Every request fences a concurrently pending recovery, including repeats. */
    fault_event();
    amr_critical_exit();
}

bool amr_safety_dir_allowed(amr_move_dir_t dir)
{
    bool allowed;

    if ((unsigned)dir >= (unsigned)AMR_MOVE_COUNT) {
        return false;   /* 越界一律不放行 */
    }

    amr_critical_enter();
    /* 在同一个临界区里一次性读齐，避免两次读取之间状态被更新，
       出现"总使能说可以、方向位说不行"的不一致快照。 */
    allowed = s_have_input
              && (s_latched == FAULT_BIT_NONE)
              && ((s_dir_block & (1u << (unsigned)dir)) == 0u);
    amr_critical_exit();

    return allowed;
}

fault_bitmap_t amr_safety_faults(void)
{
    fault_bitmap_t v;

    amr_critical_enter();
    v = s_latched;
    amr_critical_exit();

    return v;
}

bool amr_safety_src_active(amr_safety_src_t src)
{
    bool v;

    if ((unsigned)src >= (unsigned)AMR_SSRC_COUNT) {
        return false;
    }

    amr_critical_enter();
    v = s_active[src];
    amr_critical_exit();

    return v;
}

fault_bitmap_t amr_safety_owned_mask(void)
{
    unsigned i;
    fault_bitmap_t mask = FAULT_BIT_BMS_OFFLINE | FAULT_BIT_BMS_LOW_SOC | FAULT_BIT_SOFT_ESTOP;

    for (i = 0u; i < (sizeof(k_latching) / sizeof(k_latching[0])); i++) {
        mask |= src_fault_bit(k_latching[i]);
    }

    return mask;
}

/* ------------------------------------------------------------------ */
/* 复位授权                                                            */
/* ------------------------------------------------------------------ */

amr_rc_t amr_safety_clear(fault_bitmap_t mask)
{
    unsigned i;
    fault_bitmap_t owned = amr_safety_owned_mask();
    amr_rc_t rc = AMR_OK;

    if (mask == FAULT_BIT_NONE) {
        return AMR_ERR_PARAM;
    }

    amr_critical_enter();

    /* ⚠️ 关键：信号**当前仍然有效**时拒绝清除。
       否则会出现"急停按钮还按着，却把它清掉了"—— 锁存就成了摆设。
       检查必须与实际的清零在同一个临界区内完成，否则两次操作之间
       输入可能变化，判定就不再对应真实状态。 */
    for (i = 0u; i < (sizeof(k_latching) / sizeof(k_latching[0])); i++) {
        const amr_safety_src_t s = k_latching[i];
        const fault_bitmap_t bit = src_fault_bit(s);

        if (((mask & bit) != 0u) && s_active[s]) {
            rc = AMR_ERR_STATE;
            break;
        }
    }


    if (rc == AMR_OK) {
        /* 只清本模块名下的位：mask 里别的位（例如 CAN 总线故障）
           不属于本模块，静默忽略而不是报错 —— 调用方可能一次提交
           一组授权位，不该因为混入无关位就整体失败。 */
        s_latched &= ~(mask & owned);
    }

    amr_critical_exit();

    return rc;
}
