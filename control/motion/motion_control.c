/**
 * @file    motion_control.c
 * @brief   L4 运动环实现 —— 契约与设计理由见 interfaces/motion_control.h。
 *
 * 三个来自现场、直接决定本文件写法的结论：
 *
 *   1. **停车必须主动发 0**：驱动器保持最后一次收到的设定值，
 *      "停止发送"等于"保持上一次的速度继续跑"（§6.3.2 的通道性质）。
 *
 *   2. 左右轮容量检查及提交使用同一短临界区；容量不足时整体退让。
 *      意外硬件错误仍可能产生部分提交，不能报告双侧执行成功。
 *
 *   3. **"轮子不转"有七八个可能原因**，现场看不出是哪一个
 *      ⇒ 每次都把"为什么没动"记进一个枚举，诊断行直接打印。
 */
#include "motion_control.h"

#include "chassis_control.h"
#include "cmd_arbiter.h"
#include "cmd_snapshot.h"
#include "motor_device.h"
#include "safety_supervisor.h"
#include "startup_supervisor.h"
#include "critical.h"

#include <string.h>
#include "zero_retry.h"

/* ------------------------------------------------------------------ */
/* 常量                                                                */
/* ------------------------------------------------------------------ */

/**
 * 停止期间重发"0"的间隔。
 *
 * 不每拍重发：5 ms × 2 台 = 400 帧/s，白吃两成总线带宽。
 * 但也不能只发一次：驱动器中途重启、掉使能再恢复时，它手上没有 0 ——
 * 而"停住"这件事没有第二次机会。
 */

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

static amr_motion_status_t s_status;
static amr_zero_retry_t s_zero;
static uint32_t s_stop_session, s_stop_revision;
static uint8_t s_stop_mask;

/**
 * 里程计基准的时间分界：**第一条运动指令发出的时刻**。
 *
 * ⚠️ 为什么需要它（2026-10-08 台架第三轮）：光判"发过命令没有"不够 ——
 *    驱动器在使能期发过一帧**位置 0** 的 TPDO2，那个 0 被缓存下来；
 *    等我们下命令时 `fb_seen` 已是 true、而缓存的位置还是 0，
 *    于是基准被取成 0，紧接着真实的绝对位置（右轮 109 转）一到就是一次巨跳。
 *    ⇒ **基准必须来自"命令之后新到的那一帧"**，不能是任何更早的缓存值。
 */
static bool          s_cmd_started;
static amr_time_us_t s_cmd_start;

/**
 * 解算侧的左右 ↔ 电机角色。
 *
 * ⚠️ 显式列出，不靠"两个枚举的顺序恰好一致" —— 那是一条**看不见的耦合**：
 *    将来谁在 `amr_motor_role_t` 中间插一个角色，车就会左右反着动，
 *    而两处代码看起来都对。
 */
static const amr_motor_role_t s_role[AMR_CHASSIS_WHEELS] = {
    AMR_MOTOR_WALK_LEFT,    /* AMR_CHASSIS_LEFT  */
    AMR_MOTOR_WALK_RIGHT    /* AMR_CHASSIS_RIGHT */
};

/* ------------------------------------------------------------------ */
/* 内部                                                                */
/* ------------------------------------------------------------------ */

static uint8_t go_stop(amr_motion_stop_t reason, amr_time_us_t now, bool force_zero)
{
    const bool entering = s_status.reason != reason;
    if (entering) {
        s_status.stops++;
        s_status.reason = reason;
        s_zero.busy = false;
        amr_motor_stop_verified((1u << AMR_MOTOR_WALK_LEFT) | (1u << AMR_MOTOR_WALK_RIGHT), now);
    }
    s_status.active = false;
    amr_arbiter_reset();
    if (!amr_zero_retry_due(&s_zero, now, force_zero || entering)) { return 0u; }
    const amr_motor_role_t one = s_zero.which ? AMR_MOTOR_WALK_LEFT : AMR_MOTOR_WALK_RIGHT;
    const amr_rc_t rc = amr_motor_set_target(one, 0);
    if (rc == AMR_OK) {
        const unsigned index = one == AMR_MOTOR_WALK_LEFT ? 0u : 1u;
        s_status.drive[index] = 0;
        s_status.zero_submitted_mask |= (uint8_t)(1u << index);
        s_status.zero_submitted_at[index] = now;
    }
    amr_zero_retry_result(&s_zero, now, rc);
    return rc == AMR_OK ? (one == AMR_MOTOR_WALK_LEFT ? 1u : 2u) : 0u;
}

static void track_stop(const cmd_snapshot_t *cmd, uint8_t submitted,
                       amr_time_us_t now)
{
    if ((s_stop_session != cmd->session) ||
        (s_stop_revision != cmd->validity.seq)) {
        s_stop_session = cmd->session;
        s_stop_revision = cmd->validity.seq;
        s_stop_mask = 0u;
    }
    s_stop_mask |= submitted;
    if (s_stop_mask == 3u) { cmd_snapshot_mark_executed(cmd, now); }
}

/* ------------------------------------------------------------------ */
/* 对外                                                                */
/* ------------------------------------------------------------------ */

void amr_motion_init(void)
{
    (void)memset(&s_status, 0, sizeof(s_status));
    (void)memset(&s_zero, 0, sizeof(s_zero));
    s_stop_mask = 0u;
    s_stop_session = s_stop_revision = 0u;
    s_cmd_started = false;
    s_cmd_start   = 0u;

    amr_arbiter_init();
}

void amr_motion_update_odom(amr_time_us_t now)
{
    int32_t            pos[AMR_CHASSIS_WHEELS];
    amr_motor_status_t st;
    unsigned           i;

    /* ⚠️ **发出过运动指令之前，任何位置变化都不是我们造成的**（2026-10-08 台架定案）。

       前两轮台架都被这一点污染：车一动没动，里程计就先跳出 1665 / 3188 mm。
       根因是同一个 —— **驱动器在使能期真的发过带位置 0 的 TPDO2**，
       于是"0 → 绝对位置（53 转）"被当成了位移。
       上一轮加的"必须已就绪"没能拦住它（那一帧就是就绪之后到的）。

       这次换成一条**有物理含义**的判据，而不是再叠一层时间窗：
         **没下过命令，就不可能有位移。**
       ⇒ 只有发过运动指令（`cmds > 0`）之后，第一对反馈才作为基准。
         这同时挡掉"使能期的乱帧"与"上电时的绝对位置"。 */
    if (!s_cmd_started) {
        return;
    }

    for (i = 0u; i < AMR_CHASSIS_WHEELS; i++) {
        amr_motor_read_status(s_role[i], &st);

        /* ⚠️ 位置反馈要进里程计，必须同时满足两条（2026-10-08 台架两轮实测）：

           ① **收到过**反馈 —— 驱动器报的是**绝对位置**（实测 n1 = 53 转），
              而 `position_inc` 在第一帧之前是 0。"0 → 53 转"不是位移。
           ② **该台已就绪（READY）** —— 这条是第二轮台架补上的：
              只满足 ① 时，里程计仍会跳（`od=1665 th=-4242`，反算正好是
              一侧 53 转）。因为**使能过程本身会产生反馈**，而那些反馈里的
              位置不是"我们让它走出来的"。
              ⇒ **电机没就绪之前的位置一律不算位移** —— 那段时间我们根本没打算让它动，
                把它算进里程计，等于承认"未受控的位移也算数"。

           ⚠️ 且必须**两侧都**满足：差速里程计要的是两侧的平均与差值，
              一边是假的就等于全错。node1/2 静止时完全不发反馈 ⇒
              上电后一段时间里程计就是不起作用的 —— 这是**对的**
              （没有数据时输出 0 比输出错值好），不是缺陷。 */
        if (!st.fb_seen || (st.state != AMR_MOTOR_ST_READY)) {
            return;
        }
        /* ⚠️ 而且那一帧必须是**命令之后**到的：命令之前缓存的位置可能是
           使能期的 0（实测见过），拿它当基准就是几十米的假位移。 */
        if (!amr_time_reached(st.last_fb, s_cmd_start)) {
            return;
        }
        pos[i] = st.position_inc;
    }
    amr_chassis_odom_update(pos, now);
}

void amr_motion_update(amr_time_us_t now)
{
    cmd_snapshot_t cmd;
    int32_t        drive[AMR_CHASSIS_WHEELS];
    amr_rc_t       worst = AMR_OK;

    /* 判据顺序 = 诊断顺序：**第一条不成立的就是根因**。
       所以把"更可能是根因"的排在前面（没命令 > 安全 > 命令自身 > 参数 > 电机）。 */
    if (!cmd_snapshot_read_valid(&cmd, now)) {
        s_stop_mask = 0u;
        go_stop(AMR_MOTION_STOP_NO_CMD, now, false);
        return;
    }
    if (!amr_safety_motion_enabled() || !amr_startup_permitted(SS_P_CHASSIS, now)) {
        s_stop_mask = 0u;
        go_stop(AMR_MOTION_STOP_SAFETY, now, false);
        return;
    }
    if (cmd.chassis.mode != CMD_MODE_VELOCITY) {
        track_stop(&cmd, go_stop(AMR_MOTION_STOP_MODE, now, false), now);
        return;
    }
    if (!cmd.chassis.enable) {
        track_stop(&cmd, go_stop(AMR_MOTION_STOP_DISABLED, now, false), now);
        return;
    }
    /* ---- 命令平滑（L3 `cmd_arbiter`）----
       ⚠️ **位置在差速解算之前**：要先让 `(v, ω)` 连续，再交给差速 ⇒
          "直行切原地转"这类切换的**轨迹**才是连续的。若放到解算之后按两个
          轮子各自限幅，两条轮速曲线会各自去追目标 ⇒ 曲率在切换瞬间跳变，
          而车轮、日志、里程计**全都正常**，只有走出来的弧线不对。
       ⚠️ 这里**只平滑正常命令**。上面每一条 `go_stop` 都已绕过本模块
          （"停"要的是确定，不是舒适）。 */
    s_stop_mask = 0u;
    amr_arbiter_apply(now, &cmd.chassis.linear, &cmd.chassis.angular);

    if (amr_chassis_twist_to_drive(&cmd.chassis, drive) != AMR_OK) {
        /* 参数未实测时这里返回 AMR_ERR_STATE —— **不拿 TBD 换算**：
           拿"待测量"算出来的轮速看着像数、其实是错的，比直接停下危险得多。 */
        go_stop(AMR_MOTION_STOP_PARAM, now, false);
        return;
    }

    amr_critical_enter();
    if (!amr_safety_motion_enabled() || !amr_startup_permitted(SS_P_CHASSIS, now)) {
        amr_critical_exit();
        go_stop(AMR_MOTION_STOP_SAFETY, now, true);
        return;
    }
    worst = amr_motor_set_walk_targets(drive);
    amr_critical_exit();
    s_status.drive[0] = drive[0];
    s_status.drive[1] = drive[1];
    if (worst == AMR_OK) {
        for (unsigned index = 0u; index < 2u; ++index) {
            if (drive[index] != 0) {
                s_status.zero_submitted_mask &= (uint8_t)~(1u << index);
            } else {
                s_status.zero_submitted_mask |= (uint8_t)(1u << index);
                s_status.zero_submitted_at[index] = now;
            }
        }
    }

    /* 门禁BUSY没有提交任何一侧，下个控制周期重试，状态不变。
       HAL异常也沿用BUSY返回策略，可能部分提交；本拍不确认执行序号。
       不在控制任务中等待邮箱。 */
    if (worst == AMR_ERR_BUSY) {
        return;
    }

    if (worst != AMR_OK) {
        /* 进入停车路径，逐侧提交零速；BUSY时保留该侧，10ms后重试。
           这里不能保证两侧立即收到零速，停止验证继续监督实际速度。 */
        go_stop((worst == AMR_ERR_NOT_READY) ? AMR_MOTION_STOP_NOT_READY
                                             : AMR_MOTION_STOP_BUSY, now, true);
        return;
    }

    if (!s_cmd_started) {
        /* 记住**第一条**运动指令的时刻 —— 里程计基准的时间分界（见上方说明） */
        s_cmd_started = true;
        s_cmd_start   = now;
    }

    s_status.cmds++;
    cmd_snapshot_mark_executed(&cmd, now);
    s_status.active = true;
    s_status.reason = AMR_MOTION_STOP_NONE;
}

void amr_motion_read_status(amr_motion_status_t *out)
{
    amr_chassis_odom_t odom;

    if (out == NULL) {
        return;
    }

    *out = s_status;

    amr_chassis_odom_read(&odom);
    out->odom_distance   = odom.distance;
    out->odom_theta      = odom.theta;
    out->odom_turn_ready = odom.turn_ready;
}

const char *amr_motion_stop_name(amr_motion_stop_t reason)
{
    switch (reason) {
    case AMR_MOTION_STOP_NONE:      return "RUN";
    case AMR_MOTION_STOP_NO_CMD:    return "NOCMD";
    case AMR_MOTION_STOP_SAFETY:    return "SAFETY";
    case AMR_MOTION_STOP_MODE:      return "MODE";
    case AMR_MOTION_STOP_DISABLED:  return "DISABLED";
    case AMR_MOTION_STOP_NOT_READY: return "MOTOR";
    case AMR_MOTION_STOP_PARAM:     return "PARAM";
    case AMR_MOTION_STOP_BUSY:      return "TXBUSY";
    default:                        return "?";
    }
}
