/**
 * @file    lift_autohome.h
 * @brief   顶升上电自动 HOME 调度（ADR-0002）。
 *
 * 分层：interfaces/（L0）只放声明与纯数据结构，实现见 app/lift_autohome.c。
 *       本模块**不碰 CAN/GPIO/ROS/堆**，也不新造回零算法 —— 它只负责
 *       "什么时候该自动发起一次 HOME"以及"只发起一次"。
 *
 * ===========================================================================
 * 与旋转 auto_home 的关系
 * ===========================================================================
 *
 *   旋转的上电自动回零由 codex 侧负责（rotate_runtime.c 的 s_auto_attempted），
 *   本模块只覆盖**顶升**。两者语义对称：一次性、失败不自动重试、重连不恢复。
 *
 * ===========================================================================
 * 闸门：本地人工确认（ADR-0002 决策 2）
 * ===========================================================================
 *
 *   "上电就动"本身有风险（托盘上可能有货、下方可能有人），所以本条不是
 *   无条件自动：`inputs.confirmed` 必须为真才放行。该标志由**上层编排**
 *   在物理窗口点击 + 5 秒倒计时之后置位，本模块不自己读按钮、不读 ROS。
 *
 *   本模块没有空闲 DI 可用（8 路已被急停/防撞/限位占满），因此闸门落在
 *   主机侧本地窗口工具，不在固件里做去抖。
 *
 * ===========================================================================
 * 速度为什么是 2 mm/s（ADR-0002 决策 3）
 * ===========================================================================
 *
 *   行程 72mm：0.5mm/s 需 144s > execution_timeout_ms 上限 120s，从高位
 *   HOME 必然超时；2mm/s 约 36s，给细寻与保持留足余量。生产 10mm/s 更快，
 *   但当前位置与载荷未知，不用于自动 HOME。
 */
#ifndef AMR_LIFT_AUTOHOME_H
#define AMR_LIFT_AUTOHOME_H

#include "amr_types.h"
#include "mechanism_action.h"

/** 自动 HOME 速度：2 mm/s（ADR-0002）。 */
#define AMR_LIFT_AUTOHOME_SPEED_UM_S   2000

/** 自动 HOME 执行期限：与标准 Action 上限一致（120 s）。 */
#define AMR_LIFT_AUTOHOME_TIMEOUT_US   120000000u

/**
 * 自动 HOME 的内部动作 ID。
 *
 * 取 UINT32_MAX 与旋转一致：它不是主控下发的业务 ID，避免与正常 Goal 混淆；
 * 也意味着"自动 HOME 占用一次尝试"，显式 HOME 同样会消耗掉这次机会。
 */
#define AMR_LIFT_AUTOHOME_ACTION_ID    UINT32_MAX

/* ------------------------------------------------------------------ */
/* 放行前置条件（由调用方填充；本模块不自己读硬件）                     */
/* ------------------------------------------------------------------ */

typedef struct {
    bool safety_ok;        /**< 急停/防撞已释放、无待处理锁存                */
    bool motion_allowed;   /**< 安全表决允许运动                            */
    bool bms_ok;           /**< BMS 在线且本次启动有新鲜有效样本              */
    bool motor_ready;      /**< 顶升驱动器已 READY（走完使能序列）            */
    bool feedback_ok;      /**< 机构反馈新鲜、已停车确认且保持已验证           */
    bool params_measured;  /**< 机构参数已装载且 measured=true                */
    bool online;           /**< Agent 会话就绪（自动 HOME 不脱离 Agent）       */
    bool confirmed;        /**< ★本地人工确认已通过（闸门 A）                 */
    amr_time_us_t now;
} lift_autohome_inputs_t;

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

typedef enum {
    AMR_LIFT_AUTOHOME_IDLE = 0,  /**< 未武装                                   */
    AMR_LIFT_AUTOHOME_WAITING,   /**< 已武装，等待条件与确认                    */
    AMR_LIFT_AUTOHOME_RUNNING,   /**< HOME 进行中                              */
    AMR_LIFT_AUTOHOME_DONE       /**< 唯一一次机会已用掉（成功或放弃）           */
} lift_autohome_state_t;

typedef struct {
    lift_autohome_state_t state;
    bool     started;          /**< 是否已发起过 HOME                        */
    bool     homed;            /**< 顶升当前 homed（透传内核状态）             */
    uint32_t boot_generation;
    uint32_t action_id;
    mechanism_reason_t reason; /**< DONE 时的原因（成功为 NONE）               */
} lift_autohome_t;

/* ------------------------------------------------------------------ */
/* 接口                                                                */
/* ------------------------------------------------------------------ */

/** 初始化：未武装、未发起。boot_generation 用于跨重启失效。 */
void amr_lift_autohome_init(lift_autohome_t *a, uint32_t boot_generation);

/**
 * @brief 重新武装（新一轮人工确认后调用）。
 *
 * 只有现场重新确认过才允许再来一次；**不提供"自动重试"入口** —— 失败后必须
 * 人工重新确认，这与 ADR-0002"只尝试一次"一致（一次 = 每一轮人工确认一次）。
 */
void amr_lift_autohome_rearm(lift_autohome_t *a);

/**
 * @brief 放行判据：全部为真才允许自动 HOME。
 *
 * 纯函数，便于主机单测覆盖每一种缺失条件。缺任何一项都返回 false，
 * 且**不区分原因**——诊断由调用方按自己掌握的字段打印，本模块不猜。
 */
bool amr_lift_autohome_ready(const lift_autohome_inputs_t *in);

/**
 * @brief 条件满足时构造一个可直接 submit 的 HOME 请求。
 *
 * @return AMR_OK           已构造，*out 可提交
 *         AMR_ERR_PARAM    参数为空
 *         AMR_ERR_STATE    尚未放行 / 已发起过 / 状态不是 WAITING
 *
 * ⚠️ 返回 OK 即代表"这次机会被用掉"，调用方应随即 observe 内核状态；
 *    若 submit 本身失败，也要靠 observe 把状态推到 DONE，不能回到 WAITING。
 */
amr_rc_t amr_lift_autohome_build(lift_autohome_t *a,
                                 const lift_autohome_inputs_t *in,
                                 mechanism_action_request_t *out);

/** 透传内核状态：更新 homed，并在终态时把本模块推到 DONE。 */
void amr_lift_autohome_observe(lift_autohome_t *a,
                               const mechanism_action_status_t *action);

#endif /* AMR_LIFT_AUTOHOME_H */
