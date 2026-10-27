/**
 * @file    mechanism_control.c
 * @brief   L3 机构运动环 —— 契约与设计理由见 interfaces/mechanism_control.h。
 */
#include "mechanism_control.h"

#include "chassis_control.h"   /* AMR_CHASSIS_INC_PER_RPM：**驱动器**的速度标度，
                                   四台同一型号、跨三种机构实测一致（can-protocol §6.1）*/
#include "motor_device.h"

#include <string.h>
#include "zero_retry.h"

/* ------------------------------------------------------------------ */
/* 常量与状态                                                          */
/* ------------------------------------------------------------------ */

/** 停止期间重发"0"的间隔（理由同 motion_control：驱动器会保持最后一次设定值）。 */

/**
 * 轴 ↔ 电机角色。
 *
 * ⚠️ 与 `motion_control.c` 的同名表一样**显式列出**，不靠"两个枚举顺序恰好一致" ——
 *    那是一条看不见的耦合：谁在 `amr_motor_role_t` 中间插一个角色，机构就会
 *    动错轴，而两处代码看起来都对。**举升驱动的动作比车轮危险得多。**
 */
static const amr_motor_role_t s_role[AMR_MECH_COUNT] = {
    AMR_MOTOR_LIFT,     /* AMR_MECH_LIFT   */
    AMR_MOTOR_ROTATE    /* AMR_MECH_ROTATE */
};

static amr_mech_params_t s_params;
static amr_mech_status_t s_status;
static amr_zero_retry_t s_zero;

/* ------------------------------------------------------------------ */
/* 内部                                                                */
/* ------------------------------------------------------------------ */

/** 全停（含主动发 0）。任何"不再允许动"的路径都收敛到这里。 */
static void go_stop(amr_mech_stop_t reason, amr_time_us_t now, bool force_zero)
{
    const bool entering = s_status.reason != reason;
    if (entering) {
        s_status.stops++;
        s_status.reason = reason;
        s_zero.busy = false;
        amr_motor_stop_verified((1u << AMR_MOTOR_LIFT) | (1u << AMR_MOTOR_ROTATE), now);
    }
    s_status.active = false;
    if (!amr_zero_retry_due(&s_zero, now, force_zero || entering)) { return; }
    const amr_motor_role_t one = s_zero.which ? AMR_MOTOR_LIFT : AMR_MOTOR_ROTATE;
    const amr_rc_t rc = amr_motor_set_target(one, 0);
    amr_zero_retry_result(&s_zero, now, rc);
}

/**
 * 物理速度 → 驱动器单位。
 *
 * `驱动器单位 = v(每秒) × 60 × INC_PER_RPM / 每转的物理量`
 *   ⇒ v/每转 = 每秒转数 ⇒ ×60 = 每分钟转数 ⇒ × INC_PER_RPM = 驱动器单位。
 * ⚠️ 这里除的是**驱动轴**每转的物理量（与底盘同一条教训：不是电机轴）。
 */
static int32_t to_drive(int32_t v, int32_t per_rev)
{
    if (per_rev <= 0) {
        return 0;
    }
    return (int32_t)(((int64_t)v * 60 * (int64_t)AMR_CHASSIS_INC_PER_RPM)
                     / (int64_t)per_rev);
}

/** 速度符号 + 极性 ⇒ 方向。**极性未实测时调用方已经拒绝过**（见文件头②）。 */
static amr_move_dir_t dir_of(amr_mech_axis_t axis, int32_t v)
{
    const bool pos = (v >= 0);

    if (axis == AMR_MECH_LIFT) {
        if (pos) {
            return s_params.lift_pos_is_up ? AMR_MOVE_LIFT_UP : AMR_MOVE_LIFT_DOWN;
        }
        return s_params.lift_pos_is_up ? AMR_MOVE_LIFT_DOWN : AMR_MOVE_LIFT_UP;
    }
    if (pos) {
        return s_params.arm_pos_is_cw ? AMR_MOVE_ARM_CW : AMR_MOVE_ARM_CCW;
    }
    return s_params.arm_pos_is_cw ? AMR_MOVE_ARM_CCW : AMR_MOVE_ARM_CW;
}

/** 等比夹紧到上限（不是各自截断 —— 那会悄悄改变两个轴之间的关系）。 */
static int32_t clamp_sym(int32_t v, int32_t lim)
{
    if (lim <= 0) {
        return 0;
    }
    if (v > lim) {
        return lim;
    }
    if (v < -lim) {
        return -lim;
    }
    return v;
}

/* ------------------------------------------------------------------ */
/* 对外                                                                */
/* ------------------------------------------------------------------ */

void amr_mech_init(void)
{
    (void)memset(&s_params, 0, sizeof(s_params));
    (void)memset(&s_status, 0, sizeof(s_status));
    (void)memset(&s_zero, 0, sizeof(s_zero));
    /* ⚠️ `measured` 默认 false：**上电时参数不可信**是正确初值。
       若默认 true，上电到参数写入之间就会按 0 值换算并下发。 */
}

amr_rc_t amr_mech_set_params(const amr_mech_params_t *p)
{
    if (p == NULL) {
        return AMR_ERR_PARAM;
    }

    /* 只在"声称已实测"时才校验数值 —— 未实测时允许留空，
       这样上电初始状态（全 0 + measured=false）本身是合法的。 */
    if (p->measured) {
        if ((p->lift_mm_per_rev <= 0) || (p->arm_mrad_per_rev <= 0) ||
            (p->lift_max_mm_s <= 0) || (p->arm_max_mrad_s <= 0)) {
            return AMR_ERR_PARAM;
        }
    }

    s_params = *p;
    return AMR_OK;
}

void amr_mech_update(const amr_mech_cmd_t *cmd, amr_time_us_t now)
{
    amr_mech_cmd_t empty;
    int32_t        v[AMR_MECH_COUNT];
    int32_t        drive[AMR_MECH_COUNT];
    bool           blocked = false;
    unsigned       i;

    if (cmd == NULL) {
        (void)memset(&empty, 0, sizeof(empty));
        cmd = &empty;
    }

    /* ---- 整条命令级别的判据：任一条不成立就全停 ----
       ⚠️ 顺序 = 诊断顺序，见 mechanism_control.h：**参数必须排在方向之前**，
          因为方向是从"符号 + 极性"推出来的，极性不可信时根本推不出方向。 */
    if (!amr_safety_motion_enabled()) {
        go_stop(AMR_MECH_STOP_SAFETY, now, false);
        return;
    }
    if (!cmd->enable) {
        go_stop(AMR_MECH_STOP_NO_CMD, now, false);
        return;
    }
    if (!s_params.measured) {
        go_stop(AMR_MECH_STOP_PARAM, now, false);
        return;
    }

    v[AMR_MECH_LIFT]   = clamp_sym(cmd->lift_mm_s, s_params.lift_max_mm_s);
    v[AMR_MECH_ROTATE] = clamp_sym(cmd->arm_mrad_s, s_params.arm_max_mrad_s);

    /* ---- ① 方向门控：**逐轴**，而且在碰硬件之前 ----
       ⚠️ 为什么逐轴而不是整条命令：两个轴在机械上独立，**举升到顶不应该把
          旋转也一起停掉** —— 那种"顺带砍掉"在现场表现为"有时候转不动"，
          既不像限位也不像故障，最难查。
       ⚠️ 为什么通信失败却要全停（见下）：限位是**正常的机械边界**，
          被挡的那个轴停住即可；而发送失败意味着**状态不可知**，
          此时"确定"比"效率"重要 ⇒ 全停。 */
    for (i = 0u; i < (unsigned)AMR_MECH_COUNT; i++) {
        s_status.dir[i] = dir_of((amr_mech_axis_t)i, v[i]);

        if ((v[i] != 0) && !amr_safety_dir_allowed(s_status.dir[i])) {
            v[i]    = 0;          /* 只砍掉被禁止的那个方向 */
            blocked = true;
        }
    }

    /* ---- ② 换算（门禁已在上一步把关，这里只算数） ---- */
    drive[AMR_MECH_LIFT]   = to_drive(v[AMR_MECH_LIFT],
                                      s_params.lift_mm_per_rev);
    drive[AMR_MECH_ROTATE] = to_drive(v[AMR_MECH_ROTATE],
                                      s_params.arm_mrad_per_rev);

    /* ---- ③ 下发 ---- */
    {
        amr_rc_t worst = AMR_OK;

        for (i = 0u; i < (unsigned)AMR_MECH_COUNT; i++) {
            const amr_rc_t rc = amr_motor_set_target(s_role[i], drive[i]);

            s_status.drive[i] = drive[i];
            if ((rc != AMR_OK) && (worst == AMR_OK)) {
                worst = rc;
            }
        }

        /* ⚠️⚠️ **`AMR_ERR_BUSY` 是"暂时的"，不是"故障"**（2026-10-09 现场顿挫）。
           它只表示"这一帧没塞进邮箱"⇒ 正确动作是**本拍不发、下拍重发** ✓。
           原来的写法把它并进下面的"停"分支 ✗ ⇒ 在 30% 丢帧率下，
           **每三拍就把两台归零一次** ⇒ 速度命令与 0 交替 ⇒
           机械发出**顿挫声** ✗，而代码看起来"处理了错误" ✓。
           ⇒ 这就是"把暂时失败当永久失败"的典型代价：
             它把"偶发丢帧"升级成"反复启停"。 */
        if (worst == AMR_ERR_BUSY) {
            return;                         /* 状态不动，下一拍重发 */
        }

        if (worst != AMR_OK) {
            /* ⚠️ 一台失败就**两台一起归零**：机构的位置是"状态"而不是"速度"，
               停在"举升照走、旋转没收到"的半路上，比停下危险得多。 */
            /* ⚠️ `AMR_ERR_PARAM` 必须**单独报**：`motor_device` 对 node3/4 的
               拒绝就是这个码（"角色本版不支持"）。若把它并进 TXBUSY/NOT_READY，
               现场会读到"总线忙"或"等一会就好" —— 而这两条都不成立，
               真正的原因是**这两个通道还没实测**。参数错与状态错要分开报
               （同一条规矩见 `motor_device.c` 的 `amr_motor_set_target`）。 */
            go_stop((worst == AMR_ERR_NOT_READY) ? AMR_MECH_STOP_NOT_READY
                   : (worst == AMR_ERR_PARAM)     ? AMR_MECH_STOP_PARAM
                                                  : AMR_MECH_STOP_BUSY,
                    now, true);
            return;
        }
    }

    /* ---- ④ 全零：可能是"命令就是停"（正常），也可能是被限位挡掉了（要报 DIR） ---- */
    if ((v[AMR_MECH_LIFT] == 0) && (v[AMR_MECH_ROTATE] == 0)) {
        go_stop(blocked ? AMR_MECH_STOP_DIR : AMR_MECH_STOP_NONE, now, false);
        return;
    }

    s_status.cmds++;
    s_status.active = true;
    s_status.reason = blocked ? AMR_MECH_STOP_DIR : AMR_MECH_STOP_NONE;
}

void amr_mech_read_status(amr_mech_status_t *out)
{
    if (out == NULL) {
        return;
    }
    *out = s_status;
}

const char *amr_mech_stop_name(amr_mech_stop_t reason)
{
    switch (reason) {
    case AMR_MECH_STOP_NONE:      return "RUN";
    case AMR_MECH_STOP_NO_CMD:    return "NOCMD";
    case AMR_MECH_STOP_SAFETY:    return "SAFETY";
    case AMR_MECH_STOP_PARAM:     return "PARAM";
    case AMR_MECH_STOP_DIR:       return "DIR";
    case AMR_MECH_STOP_NOT_READY: return "MOTOR";
    case AMR_MECH_STOP_BUSY:      return "TXBUSY";
    default:                      return "?";
    }
}
