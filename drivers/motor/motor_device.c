/**
 * @file    motor_device.c
 * @brief   L2 电机设备层实现 —— 见 interfaces/motor_device.h 的契约说明。
 *
 * 本文件的核心是那张**序列表** `s_seq[]`：初始化不是一段顺序代码，
 * 而是一张可逐行审阅、可单独测的步骤表。理由：
 *
 *   §6.3.5 的现场结果是"两笔写都回了接受，node2 却停在 Ready 不动"的时间敏感问题。
 *   顺序代码里这类问题只能靠读代码 + 上板复现来查；步骤表里，每一步的
 *   **等待时长与致命性**都摆在明面上，可以直接逐行对账。
 *
 * 序列表里每个致命项旁边都标了它的实测出处 —— 全部来自"被接受 ≠ 生效"
 * 这一类观察，没有一条是照手册默认值写的。
 */
#include "motor_device.h"

#include "canopen.h"
#include "../../config/motor_stop_config.h"

#include <string.h>

/* ------------------------------------------------------------------ */
/* 常量                                                                */
/* ------------------------------------------------------------------ */

/**
 * 使能级别之间的等待。
 *
 * ⚠️ 500 ms 不是保守取值，是**实测下限**：级间只隔约 10 ms 时，
 *    同一段序列 node1 侥幸通过、**node2 停在 `0x4231`（Ready）**，
 *    而两笔写都回了"接受"。见 §6.3.5。
 */
#define AMR_MOTOR_ENABLE_DWELL_US   500000u

/** 错误复位之后、进入速度模式之前的短等待。 */
#define AMR_MOTOR_RESET_DWELL_US    200000u

/** 等 `OP_EN` 的总时限（§6.3.5：超时后把 not-OP_EN 报出来，不藏）。 */
#define AMR_MOTOR_OP_WAIT_US       5000000u

/** 等 `OP_EN` 期间两次读状态字的间隔。 */
#define AMR_MOTOR_SW_POLL_STEP_US   200000u

/** 启动到"第一条响应"的宽限（判据是任何响应，不是心跳 —— 见下）。 */
/**
 * ⚠️ 只给 2 s，**不是** 10 s：宽限的目的是"别对着还没起来的驱动器白等三次
 *    SDO 超时（约 150 ms/对象）"，**不是"等心跳"**。
 *    实测这四台驱动器不发心跳 —— 按心跳给宽限会让序列白坐十几秒，
 *    表现就是"上电后什么都没发生"。
 *    宽限到期就照发 SDO，**由 SDO 自己回答在不在**。
 */
#define AMR_MOTOR_START_GRACE_US  2000000u

/**
 * 运动用的控制字。
 *
 * ⚠️ **这里带着一个未被拆开的问题，不要按"已定论"读**：
 *   §6.3.3 观察到只写 `0x0F`（bits 0~3）时驱动器"使能着、也知道目标非零、
 *   就是不采纳"，要 `0x1F`（= `0x0F | bit4`）才行；
 *   而 §6.3.4 又把"不动"的根因归到 `0x6083 = 0`。
 *   **这两条从未被分开验证过** —— 即"配好 0x6083 之后 0x0F 到底行不行"，
 *   目前没有观测。
 *
 *   取值依据：`0x1F` 有**直接的正面观测**支持，`0x0F` 有**直接的否定观测**，
 *   且原厂运动用的 `0x2F`/`0x3F` 都含 bit4（附录 A.1）。
 *   ⇒ 取 `0x1F`。**首次台架若仍不动，第一个要试的就是改回 `0x0F`**，
 *     并把结论回写 §6.3.3 / §6.3.4。
 */
#define AMR_MOTOR_CW_OP_ENABLED     0x001Fu

/** `0x6040 = 0x0086`：错误复位（bit7 上升沿；无故障时被驱动器忽略）。 */
#define AMR_MOTOR_CW_ERROR_RESET    0x0086u

/** `0x6083`/`0x6084` 的目标值：100 rps/s（附录 A.4 手册范例的报文值 107374）。 */
#define AMR_MOTOR_ACCEL_100RPS2     107374u

/**
 * CiA402 状态字分级判据：`sw & 0x6F` 与下列值比较。
 * 口径与 §6.3.5 的现场值一致 —— 那里读到的 `0x4231`/`0x4233`/`0x5237`
 * 按此掩码正是 Ready / Switched on / Operation enabled。
 */
#define AMR_MOTOR_SW_MASK           0x006Fu
#define AMR_MOTOR_SW_READY          0x0021u  /**< Ready to switch on（现场 0x4231） */
#define AMR_MOTOR_SW_SWITCHED_ON    0x0023u  /**< Switched on（现场 0x4233）       */
#define AMR_MOTOR_SW_OP_ENABLED     0x0027u  /**< Operation enabled（现场 0x5237） */

/** 状态字 bit3 = 故障。 */
#define AMR_MOTOR_SW_FAULT_BIT      0x0008u

/* 对象索引（附录 A.1） */
#define AMR_MOTOR_OBJ_CONTROLWORD   0x6040u
#define AMR_MOTOR_OBJ_STATUSWORD    0x6041u
#define AMR_MOTOR_OBJ_MODE_REQ      0x6060u
#define AMR_MOTOR_OBJ_MODE_ACT      0x6061u
#define AMR_MOTOR_OBJ_ACCEL         0x6083u
#define AMR_MOTOR_OBJ_DECEL         0x6084u
/**
 * `0x60FF` 目标速度 —— **只读**它，用来回答"我发的 0 被认了吗"。
 * 旋转 / 顶升没有急停硬回路 ⇒ 软件是它们唯一的停止手段 ⇒ 必须能验证。
 */
#define AMR_MOTOR_OBJ_TARGET_VEL    0x60FFu

/**
 * `0x603F` 错误码 / `0x60FD` 数字输入 —— **只在"OP_EN 丢失"时读一次**（诊断）。
 *
 * ★ 2026-10-09 现场：LIFT 在运行途中 `sw` 由 `0x5637` 掉到 `0x4231`
 *   （bit1/bit2 丢失、**bit3 故障位为 0**）⇒ 驱动器**自己撤了使能**，
 *   而本层当时毫无察觉：`st` 仍 READY、`f=0` ⇒ 命令照发、机构不动、永不恢复 ✗✗
 *
 * ⇒ 只有这两个对象能回答"它为什么撤使能"：
 *     · `0x603F` 错误码 ⇒ 过流 / 过载 / 内部保护
 *     · `0x60FD` 数字输入 ⇒ **限位是否变位**（驱动器侧的安全限位回路）
 *   ⚠️ 读必须走 `status_poll_finish`（SDO 通道唯一使用者），不能另开 ✗。
 */
#define AMR_MOTOR_OBJ_ERROR_CODE    0x603Fu
#define AMR_MOTOR_OBJ_DIGITAL_IN    0x60FDu

/**
 * `0x2010` —— 输入输出口参数区（手册 §7.9）。
 *
 * ★ 2026-10-09 根因：数字输入功能 `0001=使能`，语义是
 *   「DI=1 ⇒ 控制字=2020.0F；**DI=0 ⇒ 控制字=0x06（Shutdown）**」。
 *   这与实测掉使能指纹**逐字吻合**：标准 Shutdown 转换（`0x4231`、bit4 保持）、
 *   `0x603F=0`（不是故障）、限位位置锁存=0（不是限位）、位置固定（DI 线缆在
 *   -480000 处被机械拉扯 ⇒ 瞬时断开 ⇒ Shutdown）。
 *   ⇒ 掉使能时读 DIN1~5 功能（sub 03~07），定位是哪个 DI 被配成了"使能"。
 */
#define AMR_MOTOR_OBJ_IO_PARAM      0x2010u   /**< sub 03~07 = DIN1~5 功能编码 */

/** 每多少次状态字轮询里插一次目标速度回读（SW_POLL 的 4 倍）。 */
#define AMR_MOTOR_TGT_POLL_DIV      4u

/* ------------------------------------------------------------------ */
/* 序列表                                                              */
/* ------------------------------------------------------------------ */

typedef enum {
    STEP_WRITE = 0,   /**< 写 `index/sub = value`                              */
    STEP_VERIFY,      /**< 读 `index/sub`，期望 `value`（`fatal` 决定不符怎么办） */
    STEP_DWELL,       /**< 等待 `us`                                           */
    STEP_WAIT_SW      /**< 反复读 `0x6041`，等 `(sw & mask) == value`，上限 `us` */
} step_kind_t;

typedef struct {
    step_kind_t kind;
    uint16_t    index;
    uint8_t     sub;
    uint8_t     size;      /**< WRITE 的字节数                                  */
    uint32_t    value;     /**< WRITE：写入值；VERIFY / WAIT_SW：期望值          */
    uint32_t    mask;      /**< VERIFY / WAIT_SW：比较掩码（0 = 整值比较）        */
    uint32_t    us;        /**< DWELL：时长；WAIT_SW：总时限                     */
    bool        fatal;     /**< 该步不成立时是否直接判故障                        */
    const char *what;
} motor_step_t;

static const motor_step_t s_seq[] = {
    /* 0 */ { STEP_WRITE, AMR_MOTOR_OBJ_CONTROLWORD, 0u, 2u, AMR_MOTOR_CW_ERROR_RESET, 0u, 0u, false,
              "错误复位 0x6040=0x0086（无故障时被忽略）" },
    /* 1 */ { STEP_DWELL, 0u, 0u, 0u, 0u, 0u, AMR_MOTOR_RESET_DWELL_US, false,
              "等复位生效" },
    /* 2 */ { STEP_WRITE, AMR_MOTOR_OBJ_MODE_REQ, 0u, 1u, 3u, 0u, 0u, false,
              "请求速度模式 0x6060=3" },
    /* 3 */ { STEP_VERIFY, AMR_MOTOR_OBJ_MODE_ACT, 0u, 0u, 3u, 0u, 0u, true,
              "0x6061 实际模式必须是 3（0x6060 只是请求值，写进去不等于切过去）" },
    /* 4 */ { STEP_WRITE, AMR_MOTOR_OBJ_ACCEL, 0u, 4u, AMR_MOTOR_ACCEL_100RPS2, 0u, 0u, false,
              "梯形加速度 0x6083=107374" },
    /* 5 */ { STEP_VERIFY, AMR_MOTOR_OBJ_ACCEL, 0u, 0u, AMR_MOTOR_ACCEL_100RPS2, 0u, 0u, true,
              "回读 0x6083 —— 实测原值 0，模式 3 下速度永远爬不起来（§6.3.4）" },
    /* 6 */ { STEP_WRITE, AMR_MOTOR_OBJ_DECEL, 0u, 4u, AMR_MOTOR_ACCEL_100RPS2, 0u, 0u, false,
              "梯形减速度 0x6084 —— 它决定停车有多急，不能只写加速度" },
    /* 7 */ { STEP_VERIFY, AMR_MOTOR_OBJ_DECEL, 0u, 0u, AMR_MOTOR_ACCEL_100RPS2, 0u, 0u, true,
              "回读 0x6084" },
    /* 8 */ { STEP_WRITE, AMR_MOTOR_OBJ_CONTROLWORD, 0u, 2u, 0x0006u, 0u, 0u, false,
              "Shutdown 0x6040=0x0006" },
    /* 9 */ { STEP_DWELL, 0u, 0u, 0u, 0u, 0u, AMR_MOTOR_ENABLE_DWELL_US, false,
              "级间 500 ms（10 ms 时 node2 停在 Ready，§6.3.5）" },
    /* 10 */ { STEP_VERIFY, AMR_MOTOR_OBJ_STATUSWORD, 0u, 0u, AMR_MOTOR_SW_READY, AMR_MOTOR_SW_MASK, 0u, false,
               "应为 Ready to switch on（非致命：继续走，最终以 OP_EN 为准）" },
    /* 11 */ { STEP_WRITE, AMR_MOTOR_OBJ_CONTROLWORD, 0u, 2u, 0x0007u, 0u, 0u, false,
               "Switch on 0x6040=0x0007" },
    /* 12 */ { STEP_DWELL, 0u, 0u, 0u, 0u, 0u, AMR_MOTOR_ENABLE_DWELL_US, false,
               "级间 500 ms" },
    /* 13 */ { STEP_VERIFY, AMR_MOTOR_OBJ_STATUSWORD, 0u, 0u, AMR_MOTOR_SW_SWITCHED_ON, AMR_MOTOR_SW_MASK, 0u, false,
               "应为 Switched on（现场 0x4233）—— 只发 0x0F 跳级时正是停在这里" },
    /* 14 */ { STEP_WRITE, AMR_MOTOR_OBJ_CONTROLWORD, 0u, 2u, AMR_MOTOR_CW_OP_ENABLED, 0u, 0u, false,
               "Enable operation（含 bit4，见文件顶部说明）" },
    /* 15 */ { STEP_DWELL, 0u, 0u, 0u, 0u, 0u, AMR_MOTOR_ENABLE_DWELL_US, false,
               "级间 500 ms" },
    /* 16 */ { STEP_WAIT_SW, AMR_MOTOR_OBJ_STATUSWORD, 0u, 0u, AMR_MOTOR_SW_OP_ENABLED, AMR_MOTOR_SW_MASK,
               AMR_MOTOR_OP_WAIT_US, true,
               "等 OP_EN —— 唯一硬门槛：等不到就报故障，不带着不可用的驱动器跑" }
};

#define MOTOR_SEQ_LEN   (sizeof(s_seq) / sizeof(s_seq[0]))

/* ------------------------------------------------------------------ */
/* 运行时                                                              */
/* ------------------------------------------------------------------ */

typedef struct {
    bool              started;
    amr_motor_state_t state;
    unsigned          step;
    amr_time_us_t     step_at;      /**< 进入当前步的时刻（DWELL / WAIT_SW 用） */
    amr_time_us_t     poll_at;      /**< 本步内上一次发起 SDO 的时刻 */
    bool              step_polled;  /**< 本步内是否已经发起过（WAIT_SW 的首发不等间隔） */
    amr_time_us_t     started_at;
    bool              sdo_pending;
    bool walk_inhibit,walk_released,walk_release_write,walk_release_ack;
    uint32_t walk_recovery_epoch;
    amr_time_us_t walk_stop_at,walk_write_at;
    uint8_t walk_release_tries;
    amr_time_us_t     sw_poll_at;   /**< READY 下轮询状态字的时刻 */
    /** **在途 SDO 读的是哪个对象** —— 状态字与目标速度轮流发，
        取结果时必须知道手里这份是谁的（见 `status_poll_finish`）。 */
    uint16_t          poll_obj;
    amr_time_us_t velocity_poll_at, velocity_requested_at;
    bool velocity_sdo_seen;
    int32_t velocity_sdo;
    amr_time_us_t last_velocity_sdo;
    uint32_t velocity_sdo_reads, velocity_sdo_errors;
    amr_time_us_t position_poll_at,position_requested_at,last_position_sdo;
    bool position_sdo_seen;
    int32_t position_sdo;
    uint32_t position_sdo_reads,position_sdo_errors;
    uint32_t tpdo2_config[4];
    uint8_t tpdo2_config_valid, tpdo2_config_next;
    uint8_t           poll_tick;    /**< 轮询计数：每 N 次插一次目标速度回读 */
    int32_t           target_cmd;   /**< `0x60FF` 回读值（驱动器**认**的设定值） */
    bool target_cmd_seen;
    amr_time_us_t last_target_cmd;
    amr_time_us_t target_requested_at, lift_target_poll_at;

    /* "OP_EN 丢失"诊断 —— 见 AMR_MOTOR_OBJ_ERROR_CODE 的说明（2026-10-09） */
    uint32_t          op_lost_n;    /**< 丢失 OP_EN（被撤使能）的次数；每次都自愈 */
    uint16_t          err_code;     /**< 最近一次 `0x603F` 错误码                  */
    uint32_t          digital_in;   /**< 最近一次 `0x60FD` 数字输入（限位是否变位） */
    uint16_t          din_func[5];  /**< DIN1~5 功能编码（0x2010.03~07，掉使能时抓） */
    uint16_t          ctrl_word;    /**< 掉使能时抓的 0x6040 控制字（0x0006=有 Shutdown 写） */
    uint8_t           diag_step;    /**< 掉使能诊断链：0 无 1 错码 2 DI 3~7 DIN1~5 8 控字 */

    /* 验证停止的状态机（见 `amr_motor_stop_verified`）*/
    bool              stop_req;     /**< 已登记"要停"                */
    uint8_t           stop_phase;   /**< 0 发 0；1 等确认；2 撤使能；3 放弃 */
    uint8_t           stop_tries;
    amr_time_us_t     stop_at;      /**< 进入本级的时刻              */
    bool              stop_sdo;     /**< 第 ③ 级的 SDO 是否已发出     */
    uint32_t          stop_shutdown_n; /**< stop_verify 实际写 0x0006 撤使能的次数 */

    /* 健康 */
    bool              alive_seen;   /**< 收到过任何响应 */
    bool              hb_seen;      /**< 收到过心跳（诊断：实测这四台不发） */
    bool              fb_seen;      /**< 收到过 TPDO2（里程计基准） */
    bool              online;
    amr_time_us_t     last_alive;
    amr_time_us_t     last_fb;
    amr_time_us_t     zero_at;      /**< 上次兜底发 0 的时刻（限流） */
    uint16_t          status_word;
    bool              sw_seen;
    amr_time_us_t     last_sw;
    int8_t            mode_actual;
    int32_t           position_inc;
    int32_t           velocity;
    uint16_t          verify_fail;
    uint16_t          sdo_fail;
    fault_bitmap_t    faults;
} motor_rt_t;

static motor_rt_t s_rt[AMR_MOTOR_ROLE_COUNT];
static bool s_velocity_poll;
static bool s_position_poll;
static bool s_lift_target_poll;
static bool s_rotate_target_poll;
static amr_lift_audit_t s_lift_audit;
static bool s_lift_audit_pending,s_lift_audit_waiting_admission;
static amr_time_us_t s_lift_audit_poll_at,s_lift_audit_admission_at;
typedef struct {uint16_t index;uint8_t sub,size;} lift_audit_spec_t;
static const lift_audit_spec_t s_lift_audit_spec[AMR_LIFT_AUDIT_FIELDS]={
    {0x1018u,1u,4u},{0x1018u,2u,4u},{0x1018u,3u,4u},{0x1018u,4u,4u},
    {0x6410u,0x17u,1u},{0x6410u,0x11u,2u},{0x6410u,0x12u,2u},
    {0x605au,0u,2u},{0x6083u,0u,4u},{0x6084u,0u,4u},
    {0x6085u,0u,4u},{0x607fu,0u,4u},{0x6040u,0u,2u},{0x6041u,0u,2u},
    {0x2010u,1u,2u},{0x2010u,0x0du,2u},{0x2010u,0x0eu,2u},
    /* OUT5 assignment is a model-dependent candidate, not brake feedback. */
    {0x2010u,0x13u,2u},{0x2010u,0x14u,2u},{0x60fdu,0u,4u}
};
static amr_rotate_audit_t s_rotate_audit;
static bool s_rotate_audit_pending,s_rotate_audit_waiting_admission;
static amr_time_us_t s_rotate_audit_poll_at,s_rotate_audit_admission_at;
static const lift_audit_spec_t s_rotate_audit_spec[AMR_ROTATE_AUDIT_FIELDS]={
    {0x1018u,1u,4u},{0x1018u,2u,4u},{0x1018u,3u,4u},{0x1018u,4u,4u},
    {0x6060u,0u,1u},{0x6061u,0u,1u},
    {0x607fu,0u,4u},{0x6080u,0u,2u},{0x6081u,0u,4u},
    {0x6083u,0u,4u},{0x6084u,0u,4u},{0x6085u,0u,4u},
    {0x605au,0u,2u},{0x605bu,0u,2u},{0x605cu,0u,2u},{0x605du,0u,2u},
    {0x605eu,0u,2u},{0x6086u,0u,2u},
    {0x60ffu,0u,4u},{0x606cu,0u,4u},{0x6040u,0u,2u},{0x6041u,0u,2u},
    {0x6410u,0x17u,1u},{0x6410u,0x12u,2u}
};
static void rotate_audit_reset(void)
{
    const bool enabled=s_rotate_audit.enabled;
    const uint32_t generation=s_rotate_audit.generation+1u;
    memset(&s_rotate_audit,0,sizeof(s_rotate_audit));
    s_rotate_audit.enabled=enabled;s_rotate_audit.generation=generation;s_rotate_audit.node_id=4u;
    s_rotate_audit_pending=s_rotate_audit_waiting_admission=false;
    s_rotate_audit_poll_at=s_rotate_audit_admission_at=0u;
    for(unsigned i=0;i<AMR_ROTATE_AUDIT_FIELDS;i++){
        s_rotate_audit.samples[i].index=s_rotate_audit_spec[i].index;
        s_rotate_audit.samples[i].subindex=s_rotate_audit_spec[i].sub;
        s_rotate_audit.samples[i].expected_size=s_rotate_audit_spec[i].size;
        s_rotate_audit.samples[i].rc=AMR_ERR_NOT_READY;
    }
}
void amr_motor_enable_rotate_audit(bool enable){s_rotate_audit.enabled=enable;}
void amr_motor_read_rotate_audit(amr_rotate_audit_t *out)
{if(out!=NULL){*out=s_rotate_audit;}}
static void rotate_audit_finish(int32_t value,uint8_t size,uint32_t abort,
    amr_rc_t rc,amr_time_us_t now)
{
    amr_lift_audit_sample_t *sample=&s_rotate_audit.samples[s_rotate_audit.next];
    sample->raw_value=size==1u?(uint32_t)value&0xffu:
        size==2u?(uint32_t)value&0xffffu:(uint32_t)value;
    sample->actual_size=size;sample->abort=abort;sample->completed=true;sample->received_at=now;
    sample->valid=rc==AMR_OK && abort==0u && size==sample->expected_size;
    sample->rc=sample->valid?AMR_OK:rc!=AMR_OK?rc:abort!=0u?AMR_ERR_IO:AMR_ERR_PARAM;
    s_rotate_audit.next++;s_rotate_audit.complete=s_rotate_audit.next==AMR_ROTATE_AUDIT_FIELDS;
    s_rotate_audit_pending=s_rotate_audit_waiting_admission=false;
}
static void lift_audit_reset(void)
{
    const bool enabled=s_lift_audit.enabled;
    const uint32_t generation=s_lift_audit.generation+1u;
    memset(&s_lift_audit,0,sizeof(s_lift_audit));
    s_lift_audit.enabled=enabled;s_lift_audit.generation=generation;
    s_lift_audit_pending=s_lift_audit_waiting_admission=false;
    s_lift_audit_poll_at=s_lift_audit_admission_at=0u;
    for(unsigned i=0;i<AMR_LIFT_AUDIT_FIELDS;i++){
        s_lift_audit.samples[i].index=s_lift_audit_spec[i].index;
        s_lift_audit.samples[i].subindex=s_lift_audit_spec[i].sub;
        s_lift_audit.samples[i].expected_size=s_lift_audit_spec[i].size;
        s_lift_audit.samples[i].rc=AMR_ERR_NOT_READY;
    }
}
void amr_motor_enable_lift_audit(bool enable)
{
    /* Boot-time API, not a second runtime SDO consumer. */
    s_lift_audit.enabled=enable;
}
void amr_motor_read_lift_audit(amr_lift_audit_t *out)
{
    if(out!=NULL){*out=s_lift_audit;}
}
static void lift_audit_finish(int32_t value,uint8_t size,uint32_t abort,
    amr_rc_t rc,amr_time_us_t now)
{
    amr_lift_audit_sample_t *sample=&s_lift_audit.samples[s_lift_audit.next];
    /* CANopen's generic value includes all four expedited payload bytes;
     * bytes outside the declared object size are padding, not object data. */
    sample->raw_value=size==1u?(uint32_t)value&0xffu:
        size==2u?(uint32_t)value&0xffffu:(uint32_t)value;
    sample->actual_size=size;sample->abort=abort;
    sample->completed=true;sample->received_at=now;
    sample->valid=rc==AMR_OK && abort==0u && size==sample->expected_size;
    sample->rc=sample->valid?AMR_OK:rc!=AMR_OK?rc:abort!=0u?AMR_ERR_IO:AMR_ERR_PARAM;
    s_lift_audit.next++;s_lift_audit.complete=s_lift_audit.next==AMR_LIFT_AUDIT_FIELDS;
    s_lift_audit_pending=s_lift_audit_waiting_admission=false;
}
void amr_motor_enable_lift_target_poll(bool enable) {s_lift_target_poll=enable;}
void amr_motor_enable_rotate_target_poll(bool enable) {s_rotate_target_poll=enable;}
void amr_motor_enable_position_poll(bool enable) {s_position_poll=enable;}

void amr_motor_enable_velocity_poll(bool enable)
{
    s_velocity_poll = enable;
}

/* ------------------------------------------------------------------ */
/* 角色 ↔ 节点                                                         */
/* ------------------------------------------------------------------ */

static uint8_t role_to_node(amr_motor_role_t role)
{
    switch (role) {
    case AMR_MOTOR_WALK_LEFT:  return 1u;   /* §6.3：左轮 = node1 */
    case AMR_MOTOR_WALK_RIGHT: return 2u;   /*       右轮 = node2 */
    case AMR_MOTOR_LIFT:       return 3u;
    case AMR_MOTOR_ROTATE:     return 4u;
    default:                   return 0u;
    }
}

uint8_t amr_motor_node_of(amr_motor_role_t role)
{
    return role_to_node(role);
}

bool amr_motor_role_of_node(uint8_t node, amr_motor_role_t *out_role)
{
    unsigned r;

    for (r = 0u; r < (unsigned)AMR_MOTOR_ROLE_COUNT; r++) {
        if (role_to_node((amr_motor_role_t)r) == node) {
            if (out_role != NULL) {
                *out_role = (amr_motor_role_t)r;
            }
            return true;
        }
    }
    return false;
}

static motor_rt_t *rt_of_node(uint8_t node)
{
    amr_motor_role_t r;

    return amr_motor_role_of_node(node, &r) ? &s_rt[r] : NULL;
}

/**
 * 机构角色（node3/4）是否允许启动。
 *
 * ✅ **2026-10-08 已置 1**（依据见下）。⚠️ 置 1 意味着**举升/旋转的功率级会被真正
 *    使能** —— 驱动器开始保持力矩，是物理变化，时刻由人决定：这个开关就是那个决定。
 *
 * 允许打开的依据（2026-10-08 台架**只读** OD 探针实测，见 can-protocol.md §6.3.7）：
 *   · 两台都在总线上（TPDO2 `0x283`/`0x284` @ ~100 Hz），状态字 `0x4231` = 无故障、未使能；
 *   · **RPDO3 映射 = `0x60FF`（目标速度）+ 32 位** ⇒ 与行走轮同构，速度模式可用；
 *   · TPDO2 映射 = `0x6063`（实际位置）⇒ 反馈解析路径完全相同；
 *   · 出厂模式是 **-4 / -3（厂商自定义）**，不是 3；
 *   · 举升的 `0x6083 = 0`、`0x6084 = 1` ⇒ 正是 §6.3.4 那个"速度永远爬不起来"的坑。
 *
 * 失效安全性：本文件的使能序列**写 `0x6060=3` 后回读 `0x6061` 必须为 3**（第 2/3 步），
 *   再写并回读 `0x6083`/`0x6084`（第 4~7 步）⇒ 上面两个出厂值都会被改掉。
 *   **若驱动器进不了模式 3，序列停在"回读不符"并报故障 ⇒ 不会使能、不会动作。**
 */
#define AMR_MOTOR_ALLOW_MECH_ROLES  1

static bool role_is_enabled(amr_motor_role_t role)
{
    if ((role == AMR_MOTOR_WALK_LEFT) || (role == AMR_MOTOR_WALK_RIGHT)) {
        return true;
    }
#if (AMR_MOTOR_ALLOW_MECH_ROLES == 1)
    return (role == AMR_MOTOR_LIFT) || (role == AMR_MOTOR_ROTATE);
#else
    /* 默认：机构角色明确拒绝（不是"等一会就好"）。见上方注释。 */
    return false;
#endif
}

/* ------------------------------------------------------------------ */
/* 故障位                                                              */
/* ------------------------------------------------------------------ */

/**
 * @brief 记一次"这台还活着"。
 *
 * ⚠️ **任何响应都算**（SDO 响应 / TPDO2 / 心跳）—— 为什么不只看心跳，见
 *    `AMR_MOTOR_ALIVE_TIMEOUT_US` 的说明（实测这四台根本不发心跳）。
 */
static void mark_alive(motor_rt_t *m, amr_time_us_t now)
{
    m->alive_seen = true;
    m->last_alive = now;
}

/** 置 / 清一个故障位。返回是否发生变化（便于只在变化时打日志）。 */
static bool fault_set(motor_rt_t *m, fault_bitmap_t bit, bool on)
{
    const fault_bitmap_t before = m->faults;

    if (on) {
        m->faults |= bit;
    } else {
        m->faults &= ~bit;
    }
    return (before != m->faults);
}

/* ------------------------------------------------------------------ */
/* 初始化序列                                                          */
/* ------------------------------------------------------------------ */

static void seq_enter(motor_rt_t *m, unsigned step, amr_time_us_t now)
{
    m->step        = step;
    m->step_at     = now;
    m->poll_at     = now;
    m->step_polled = false;
    m->sdo_pending = false;
}

static void seq_fail(motor_rt_t *m)
{
    m->state = AMR_MOTOR_ST_FAULT;
    (void)fault_set(m, FAULT_BIT_MOTOR_CIA402, true);
}

static void seq_next(motor_rt_t *m, amr_time_us_t now)
{
    if ((m->step + 1u) >= (unsigned)MOTOR_SEQ_LEN) {
        m->state      = AMR_MOTOR_ST_READY;
        m->sw_poll_at = now;
        return;
    }
    seq_enter(m, m->step + 1u, now);
}

/** 发起当前步的 SDO。返回 false 表示本拍发不出去，下拍再试。 */
static bool seq_start_sdo(motor_rt_t *m, uint8_t node, amr_time_us_t now)
{
    const motor_step_t *st = &s_seq[m->step];
    amr_rc_t rc;

    if (st->kind == STEP_WRITE) {
        rc = amr_canopen_sdo_write_u32(node, st->index, st->sub, st->value, st->size, now);
    } else {
        rc = amr_canopen_sdo_read_u32(node, st->index, st->sub, now);
    }

    if (rc != AMR_OK) {
        return false;
    }

    m->sdo_pending = true;
    m->step_polled = true;
    return true;
}

/** 本步的 SDO 已回来，判定并决定推进 / 失效。 */
static void seq_finish_sdo(motor_rt_t *m, uint8_t node, amr_time_us_t now)
{
    const motor_step_t *st = &s_seq[m->step];
    const bool     is_write = (st->kind == STEP_WRITE);
    int32_t        value = 0;
    uint32_t       abort = 0u;
    bool           ok;

    if (amr_canopen_sdo_take_result(node, &value, NULL, &abort) != AMR_OK) {
        return;
    }
    m->sdo_pending = false;

    /* ⚠️ 只有"**驱动器确实回了话**"才算活着 —— 见 AMR_CO_SDO_ABORT_REMOTE_MIN。
       绝不能写成"拿到结果就算"：超时也是结果，而超时的意思是**它没答**。
       （2026-10-08：写错过一次，后果是永远判不出离线、兜底归零也从不发生。） */
    if ((abort == 0u) || (abort >= AMR_CO_SDO_ABORT_REMOTE_MIN)) {
        mark_alive(m, now);
    }

    if (abort != 0u) {
        m->sdo_fail++;
        if (st->fatal) {
            seq_fail(m);
        } else {
            seq_next(m, now);
        }
        return;
    }

    if (is_write) {
        seq_next(m, now);          /* 写只等确认；值对不对靠下一步回读 */
        return;
    }

    /* VERIFY / WAIT_SW：带掩码的按掩码比（状态字），否则整值比（模式 / 加速度） */
    ok = (st->mask != 0u) ? (((uint32_t)value & st->mask) == st->value)
                          : ((uint32_t)value == st->value);

    if (ok) {
        if (st->index == AMR_MOTOR_OBJ_STATUSWORD) {
            m->status_word = (uint16_t)value;
            m->sw_seen = true;
            m->last_sw = now;
        } else if (st->index == AMR_MOTOR_OBJ_MODE_ACT) {
            m->mode_actual = (int8_t)value;
        }
        seq_next(m, now);
        return;
    }

    /* 不符 */
    if (st->index == AMR_MOTOR_OBJ_STATUSWORD) {
        m->status_word = (uint16_t)value;   /* 照实记下，便于诊断 */
        m->sw_seen = true;
        m->last_sw = now;
    }

    if (st->kind == STEP_WAIT_SW) {
        /* 未到时限就继续等 —— 这正是 §6.3.5 说的"等它真的进 OP_EN" */
        if (amr_time_diff(now, m->step_at) < st->us) {
            return;
        }
        m->verify_fail++;
        seq_fail(m);
        return;
    }

    m->verify_fail++;
    if (st->fatal) {
        seq_fail(m);
    } else {
        seq_next(m, now);
    }
}

static void seq_run(motor_rt_t *m, uint8_t node, amr_time_us_t now)
{
    const motor_step_t *st = &s_seq[m->step];

    if (st->kind == STEP_DWELL) {
        if (amr_time_diff(now, m->step_at) >= st->us) {
            seq_next(m, now);
        }
        return;
    }

    if (!m->sdo_pending) {
        /* WAIT_SW 按间隔重复读，不是能发就发 */
        if (m->step_polled && (amr_time_diff(now, m->poll_at) < AMR_MOTOR_SW_POLL_STEP_US)) {
            return;
        }
        if (!seq_start_sdo(m, node, now)) {
            return;                     /* canopen 槽被占 / 发不出去，下拍再试 */
        }
        m->poll_at = now;
        return;
    }

    {
        const amr_canopen_sdo_state_t s = amr_canopen_sdo_state(node);
        if ((s == AMR_CO_SDO_DONE) || (s == AMR_CO_SDO_ERROR)) {
            seq_finish_sdo(m, node, now);
        }
    }
}

/* ------------------------------------------------------------------ */
/* READY 下的状态字轮询                                                */
/* ------------------------------------------------------------------ */

/** 重走使能序列（`amr_motor_restart` 与"OP_EN 丢失自愈"共用）。 */
static void motor_restart_rt(motor_rt_t *m, amr_time_us_t now)
{
    if(m->walk_inhibit){return;} /* intentional release is never OP_EN self-healing */
    if(m==&s_rt[AMR_MOTOR_LIFT]){lift_audit_reset();}
    if(m==&s_rt[AMR_MOTOR_ROTATE]){rotate_audit_reset();}
    m->verify_fail = 0u;
    m->sdo_fail    = 0u;
    m->status_word = 0u;
    m->sw_seen = false;
    m->last_sw = 0u;
    m->target_cmd_seen=false;m->last_target_cmd=0u;
    m->mode_actual = 0;
    m->state       = AMR_MOTOR_ST_PROBING;
    m->velocity_sdo_seen = false;
    m->diag_step   = 0u;
    /* 故障位清掉（离线位会由 health_update 自行重判），SDO 槽由 canopen 层超时自清 */
    m->faults      = FAULT_BIT_NONE;
    seq_enter(m, 0u, now);
}

static void status_poll_finish(motor_rt_t *m, uint8_t node, amr_time_us_t now)
{
    int32_t  value = 0;
    uint32_t abort = 0u;
    uint8_t size = 0u;

    if (amr_canopen_sdo_take_result(node, &value, &size, &abort) != AMR_OK) {
        return;
    }
    m->sdo_pending = false;

    /* ⚠️ 同样：只有**驱动器确实回了话**才算活着。
       状态字轮询是常态下的主要活性来源，所以这里尤其不能把超时算成在线 ——
       否则驱动器掉线后本层一直在"刷新"自己的在线状态。 */
    if ((abort == 0u) || (abort >= AMR_CO_SDO_ABORT_REMOTE_MIN)) {
        mark_alive(m, now);
    }

    if(m->walk_release_write){
        m->walk_release_write=false;
        m->walk_release_ack=abort==0u;
        if(abort!=0u){(void)fault_set(m,FAULT_BIT_MOTOR_STOP_UNCONFIRMED,true);}
        return;
    }

    /* Exact owner marker: audit values must never enter SW/diagnostic chains. */
    if(node==3u && s_lift_audit_pending){
        lift_audit_finish(value,size,abort,AMR_OK,now);
        return;
    }
    if(node==4u && s_rotate_audit_pending){
        rotate_audit_finish(value,size,abort,AMR_OK,now);return;
    }

    if (m->poll_obj == 0x6063u) {
        if (abort == 0u && size == 4u) {
            m->position_sdo=value;
            m->last_position_sdo=m->position_requested_at;
            m->position_sdo_seen=true;
            m->position_sdo_reads++;
        } else {
            m->position_sdo_seen=false;
            m->position_sdo_errors++;
        }
        return;
    }
    if (m->poll_obj == 0x606cu) {
        if (abort == 0u && size == 4u) {
            m->velocity_sdo = value;
            m->last_velocity_sdo = m->velocity_requested_at;
            m->velocity_sdo_seen = true;
            m->velocity_sdo_reads++;
        } else {
            m->velocity_sdo_seen = false;
            m->velocity_sdo_errors++;
        }
        return;
    }
    if (m->poll_obj == 0x1801u) {
        const uint8_t slot = (uint8_t)(m->tpdo2_config_next - 1u);
        if (abort == 0u && slot < 4u &&
            (size == 1u || size == 2u || size == 4u)) {
            m->tpdo2_config[slot] = (uint32_t)value;
            m->tpdo2_config_valid |= (uint8_t)(1u << slot);
        }
        return;
    }
    if (abort != 0u) {
        /* 诊断链中途读失败（如对象不存在）：别卡住，直接自愈；下次掉使能会再抓 */
        if (m->diag_step != 0u) {
            motor_restart_rt(m, now);
        }
        return;              /* 这次没读到不算故障；下个周期还会再读 */
    }

    /* ⚠️ **目标速度与状态字量纲完全不同，必须分开处理。**
       把 `0x60FF` 的值当状态字会造出**假故障**：例如 16,147 = `0x3F13`，
       bit3 恰好为 1 ⇒ 会被读成"驱动器故障" ✗，而现场表现是"电机一停就报故障"。
       ⇒ 只有状态字参与故障判定；目标速度只**记录**。 */
    if (m->poll_obj == AMR_MOTOR_OBJ_TARGET_VEL) {
        if(size==4u){
            m->target_cmd=value;m->target_cmd_seen=true;
            m->last_target_cmd=m->target_requested_at;
        }
        return;
    }

    /* ---- "OP_EN 丢失"诊断链：0x603F → 0x60FD → DIN1~5 功能(0x2010.03~07) ---- */
    if (m->poll_obj == AMR_MOTOR_OBJ_ERROR_CODE) {          /* ① 错误码 */
        m->err_code   = (uint16_t)value;
        m->diag_step  = 1u;
        if (amr_canopen_sdo_read_u32(node, AMR_MOTOR_OBJ_DIGITAL_IN,
                                      0u, now) == AMR_OK) {
            m->poll_obj    = AMR_MOTOR_OBJ_DIGITAL_IN;
            m->sdo_pending = true;
            m->sw_poll_at  = now;
        }
        return;
    }

    if (m->poll_obj == AMR_MOTOR_OBJ_DIGITAL_IN) {          /* ② 数字输入 */
        m->digital_in = (uint32_t)value;
        m->diag_step  = 2u;                                 /* 下一步读 DIN1(sub03) */
        if (amr_canopen_sdo_read_u32(node, AMR_MOTOR_OBJ_IO_PARAM,
                                      0x03u, now) == AMR_OK) {
            m->poll_obj    = AMR_MOTOR_OBJ_IO_PARAM;
            m->sdo_pending = true;
            m->sw_poll_at  = now;
        }
        return;
    }

    if (m->poll_obj == AMR_MOTOR_OBJ_IO_PARAM) {            /* ③~⑦ DIN1~5 功能 */
        const uint8_t step = m->diag_step;

        if ((step >= 2u) && (step <= 6u)) {
            m->din_func[step - 2u] = (uint16_t)value;       /* DIN(step-1) 功能 */
            m->diag_step = (uint8_t)(step + 1u);
            if (step < 6u) {
                /* 读下一个 DIN：sub = step+2（DIN2=04 ... DIN5=07） */
                if (amr_canopen_sdo_read_u32(node, AMR_MOTOR_OBJ_IO_PARAM,
                                              (uint8_t)(step + 2u), now) == AMR_OK) {
                    m->poll_obj    = AMR_MOTOR_OBJ_IO_PARAM;
                    m->sdo_pending = true;
                    m->sw_poll_at  = now;
                }
            } else {
                /* DIN5 读完 ⇒ 读 0x6040 控制字（看是否被写成 0x0006） */
                m->diag_step = 7u;
                if (amr_canopen_sdo_read_u32(node, AMR_MOTOR_OBJ_CONTROLWORD,
                                              0u, now) == AMR_OK) {
                    m->poll_obj    = AMR_MOTOR_OBJ_CONTROLWORD;
                    m->sdo_pending = true;
                    m->sw_poll_at  = now;
                }
            }
        }
        return;
    }

    if (m->poll_obj == AMR_MOTOR_OBJ_CONTROLWORD) {         /* ⑧ 控制字 */
        m->ctrl_word = (uint16_t)value;
        motor_restart_rt(m, now);   /* 证据链走完 ⇒ 自愈；上层可见 st=1 */
        return;
    }

    m->status_word = (uint16_t)value;
    m->sw_seen = true;
    m->last_sw = now;
    if(m->walk_inhibit && m->walk_release_ack && amr_time_reached(now,m->walk_write_at)){
        m->walk_released=(m->status_word & AMR_MOTOR_SW_MASK)==0x0021u;
        if(m->walk_released){(void)fault_set(m,FAULT_BIT_MOTOR_STOP_UNCONFIRMED,false);}
    }
    /* bit3 = 故障 ⇒ 上报；驱动器被 0x86 复位后自动清掉 */
    (void)fault_set(m, FAULT_BIT_MOTOR_CIA402, (value & AMR_MOTOR_SW_FAULT_BIT) != 0);

    /* ★ 2026-10-09：**READY 下丢失 OP_EN 且没报故障** ⇒ 驱动器自己撤了使能。
       本层此前完全不察（实测 `st` 仍 READY、`f=0` ⇒ 命令照发、机构不动、永不恢复）✗
       ⇒ 先抓证据（`0x603F` → `0x60FD`），再重走使能序列自愈。
       ⚠️ 判据用 `AMR_MOTOR_SW_MASK` 口径（与使能序列同一套，见文件顶部）。 */
    if (!m->walk_inhibit && (m->state == AMR_MOTOR_ST_READY) &&
        ((m->status_word & (uint16_t)AMR_MOTOR_SW_MASK) != AMR_MOTOR_SW_OP_ENABLED) &&
        ((m->status_word & (uint16_t)AMR_MOTOR_SW_FAULT_BIT) == 0u)) {
        m->op_lost_n++;
        if (amr_canopen_sdo_read_u32(node, AMR_MOTOR_OBJ_ERROR_CODE,
                                      0u, now) == AMR_OK) {
            m->poll_obj    = AMR_MOTOR_OBJ_ERROR_CODE;
            m->sdo_pending = true;
            m->sw_poll_at  = now;
        } else {
            motor_restart_rt(m, now);   /* 读发不出去也别干等着：先自愈 */
        }
    }
}

static void status_poll_run(motor_rt_t *m, uint8_t node, amr_time_us_t now)
{
    if (m->sdo_pending) {
        const amr_canopen_sdo_state_t s = amr_canopen_sdo_state(node);
        if ((s == AMR_CO_SDO_DONE) || (s == AMR_CO_SDO_ERROR)) {
            status_poll_finish(m, node, now);
        }
        return;
    }

    /* Acquire fresh drive-side target and velocity before removing torque.
     * A stopped cache from before the ESTOP is not evidence of a new stop. */
    if(m->walk_inhibit && !m->walk_release_ack && m->walk_release_tries<3u &&
       m->target_cmd_seen && m->target_cmd==0 &&
       amr_time_reached(m->last_target_cmd,m->walk_stop_at) &&
       amr_time_diff(now,m->last_target_cmd)<100000u &&
       m->velocity_sdo_seen && m->velocity_sdo==0 &&
       amr_time_reached(m->last_velocity_sdo,m->walk_stop_at) &&
       amr_time_diff(now,m->last_velocity_sdo)<100000u){
        if(amr_canopen_sdo_write_u32(node,AMR_MOTOR_OBJ_CONTROLWORD,0u,0x0006u,2u,now)==AMR_OK){
            m->walk_release_write=true;m->sdo_pending=true;
            m->walk_write_at=now;m->poll_obj=AMR_MOTOR_OBJ_CONTROLWORD;
            ++m->walk_release_tries;
        }
        return;
    }

    if (amr_time_diff(now, m->sw_poll_at) >= AMR_MOTOR_SW_POLL_US) {
        uint16_t obj = AMR_MOTOR_OBJ_STATUSWORD;

        /* 每 `AMR_MOTOR_TGT_POLL_DIV` 次插一次目标速度回读。
           ⚠️ **必须走这里，不能让诊断行自己去读**：每节点只有一个在途作业，
              `take_result` 是谁先调谁拿 —— 诊断行取走会让本层永远等不到结果，
              反过来本层会把 `0x60FF` 的值当成状态字判故障（见上面 finish 处）。
              ⇒ 回读只能有一个使用者，就是本函数。 */
        /* Count admitted requests, not attempts. A deferred CAN mailbox must
         * retry the same object instead of skipping a health-status slot. */
        const uint8_t next_tick=(uint8_t)((m->poll_tick+1u)%AMR_MOTOR_TGT_POLL_DIV);
        if (next_tick == 0u) {
            obj          = AMR_MOTOR_OBJ_TARGET_VEL;
        }

        if (amr_canopen_sdo_read_u32(node, obj, 0u, now) == AMR_OK) {
            m->poll_tick   = next_tick;
            m->poll_obj    = obj;
            m->sdo_pending = true;
            m->sw_poll_at  = now;      /* 只在真的发出去了才推进计时 */
            if(obj==AMR_MOTOR_OBJ_TARGET_VEL){m->target_requested_at=now;}
        }
        return; /* 现有健康/目标读取始终优先，不被补采改变周期。 */
    }
    if(((s_lift_target_poll && node==3u) || (s_rotate_target_poll && node==4u) || m->walk_inhibit || m->stop_req) &&
       amr_time_diff(now,m->lift_target_poll_at)>=AMR_MOTOR_STOP_POLL_US){
        m->lift_target_poll_at=now;
        const amr_rc_t rc=amr_canopen_sdo_read_u32(node,AMR_MOTOR_OBJ_TARGET_VEL,0u,now);
        if(rc==AMR_OK){
            m->poll_obj=AMR_MOTOR_OBJ_TARGET_VEL;m->sdo_pending=true;
            m->target_requested_at=now;
        }else if(rc==AMR_ERR_BUSY && amr_canopen_sdo_deferred(node)){
            m->lift_target_poll_at=now-49000u;
        }
        return;
    }
    if(node==3u && s_lift_audit.enabled && !s_lift_audit.complete &&
       !m->stop_req && m->velocity==0 && m->target_cmd_seen && m->target_cmd==0 &&
       amr_time_diff(now,s_lift_audit_poll_at)>=20000u){
        s_lift_audit_poll_at=now;
        if(!s_lift_audit_waiting_admission){
            s_lift_audit_waiting_admission=true;s_lift_audit_admission_at=now;
        }
        if(amr_time_diff(now,s_lift_audit_admission_at)>=500000u){
            lift_audit_finish(0,0,0,AMR_ERR_BUSY,now);return;
        }
        const lift_audit_spec_t *spec=&s_lift_audit_spec[s_lift_audit.next];
        const amr_rc_t rc=amr_canopen_sdo_read_u32(node,spec->index,spec->sub,now);
        if(rc==AMR_OK){
            s_lift_audit.samples[s_lift_audit.next].requested_at=now;
            s_lift_audit_pending=true;m->poll_obj=spec->index;m->sdo_pending=true;
        }else if(rc!=AMR_ERR_BUSY){lift_audit_finish(0,0,0,rc,now);}
        return;
    }
    if(node==4u && s_rotate_audit.enabled && !s_rotate_audit.complete &&
       !m->stop_req && m->fb_seen && amr_time_reached(now,m->last_fb) &&
       amr_time_diff(now,m->last_fb)<100000u && m->velocity==0 &&
       m->target_cmd_seen && m->target_cmd==0 && amr_time_reached(now,m->last_target_cmd) &&
       amr_time_diff(now,m->last_target_cmd)<100000u &&
       amr_time_diff(now,s_rotate_audit_poll_at)>=20000u){
        s_rotate_audit_poll_at=now;
        if(!s_rotate_audit_waiting_admission){
            s_rotate_audit_waiting_admission=true;s_rotate_audit_admission_at=now;
        }
        if(amr_time_diff(now,s_rotate_audit_admission_at)>=500000u){
            rotate_audit_finish(0,0,0,AMR_ERR_BUSY,now);return;
        }
        const lift_audit_spec_t *spec=&s_rotate_audit_spec[s_rotate_audit.next];
        const amr_rc_t rc=amr_canopen_sdo_read_u32(node,spec->index,spec->sub,now);
        if(rc==AMR_OK){
            s_rotate_audit.samples[s_rotate_audit.next].requested_at=now;
            s_rotate_audit_pending=true;m->poll_obj=spec->index;m->sdo_pending=true;
        }else if(rc!=AMR_ERR_BUSY){rotate_audit_finish(0,0,0,rc,now);}
        return;
    }
    /* A due actual-velocity read must precede optional position reads. With
     * a slow 6063 response, its 10ms timer is already due again on completion;
     * position-first could therefore starve 606C indefinitely. Preserve health,
     * target and stop priorities above, one SDO owner, 50ms velocity cadence and
     * all request-time freshness limits. No synthetic sample or TTL extension. */
    if (((s_velocity_poll || m->walk_inhibit) && node <= 2u) || m->stop_req) {
        const bool tpdo_fresh = m->fb_seen && amr_time_reached(now, m->last_fb) &&
                               amr_time_diff(now, m->last_fb) < 50000u;
        if ((!tpdo_fresh || m->walk_inhibit || m->stop_req) &&
            amr_time_diff(now, m->velocity_poll_at) >= AMR_MOTOR_STOP_POLL_US) {
            m->velocity_poll_at = now; /* 包括BUSY，限制补采尝试频率。 */
            const amr_rc_t rc=amr_canopen_sdo_read_u32(node,0x606cu,0u,now);
            if (rc == AMR_OK) {
                m->poll_obj = 0x606cu;
                m->sdo_pending = true;
                m->velocity_requested_at = now;
            } else if (rc==AMR_ERR_BUSY && amr_canopen_sdo_deferred(node)) {
                /* Transport admission is temporary: retry next CAN tick, not at the
                 * same SYNC phase 50ms later. No frame or sample timestamp is renewed. */
                m->velocity_poll_at = now - 49000u;
            }
            return; /* one SDO admission per node and tick */
        } else if (node<=2u && m->tpdo2_config_next < 4u) {
            static const uint8_t sub[4] = {1u, 2u, 3u, 5u};
            if (amr_canopen_sdo_read_u32(node, 0x1801u,
                                         sub[m->tpdo2_config_next], now) == AMR_OK) {
                m->poll_obj = 0x1801u;
                m->sdo_pending = true;
                m->tpdo2_config_next++;
            }
            return;
        }
    }
    if (s_position_poll && node <= 2u) {
        const bool tpdo_fresh=m->fb_seen && amr_time_reached(now,m->last_fb) &&
            amr_time_diff(now,m->last_fb)<AMR_MOTOR_POSITION_POLL_US;
        if (!tpdo_fresh && amr_time_diff(now,m->position_poll_at)>=AMR_MOTOR_POSITION_POLL_US) {
            m->position_poll_at=now;
            const amr_rc_t rc=amr_canopen_sdo_read_u32(node,0x6063u,0u,now);
            if (rc==AMR_OK) {
                m->poll_obj=0x6063u;m->sdo_pending=true;m->position_requested_at=now;
            } else if (rc==AMR_ERR_BUSY && amr_canopen_sdo_deferred(node)) {
                m->position_poll_at=now-(AMR_MOTOR_POSITION_POLL_US-1000u);
            }
            return;
        }
    }
}

/* ------------------------------------------------------------------ */
/* 验证停止（软件是旋转 / 顶升唯一的停止手段）                          */
/* ------------------------------------------------------------------ */

/** 每级等待上限：留足一次 RPDO3 往返 + 一次 SDO 回读（~2 s 一次）的余量。 */
#define AMR_MOTOR_STOP_WAIT_US      (2500000u)

/** 第 ② 级重发次数。够覆盖"偶发丢帧"，又不至于把停止拖到几十秒。 */
#define AMR_MOTOR_STOP_TRIES        3u

void amr_motor_stop_verified(uint32_t role_mask, amr_time_us_t now)
{
    unsigned r;

    for (r = 0u; r < (unsigned)AMR_MOTOR_ROLE_COUNT; r++) {
        if (((role_mask & (1u << r)) == 0u) || !s_rt[r].started) {
            continue;
        }
        /* 再次登记即**从头开始**：调用方又喊了一次，说明它没看到结果 ⇒
           不能"已经在停了"就忽略 —— 那会把第二次请求吃掉。 */
        s_rt[r].stop_req   = true;
        s_rt[r].stop_phase = 0u;
        s_rt[r].stop_tries = 0u;
        s_rt[r].stop_at    = now;
        s_rt[r].stop_sdo   = false;
    }
}

/**
 * 推进一台的停止验证，由 `amr_motor_update()` 每拍调用。
 *
 * ⚠️ **四级都要能走到，第 ④ 级必须落地成一个故障位**：
 *    没有它，"我发过停止命令了"和"它真的停了"在上层看起来一模一样 ——
 *    而那正是 2026-10-09 两次失控的共同点（见 DEVELOPMENT_GUIDE §13.2 的安全缺口）。
 */
static void stop_verify_run(motor_rt_t *m, uint8_t node, amr_time_us_t now)
{
    if (!m->stop_req) {
        return;
    }

    switch (m->stop_phase) {
    case 0u:
        /* ① 发 0 */
        (void)amr_canopen_send_target(node, 0);
        m->stop_phase = 1u;
        m->stop_at    = now;
        break;

    case 1u:
        /* Fresh post-STOP target must be zero. Prefer the newest velocity
         * sample, so an older near-zero SDO cannot hide a newer moving TPDO.
         * SDO 606C also works when an event-triggered TPDO stops updating. */
        {
        /* Compare only recent sources: an event-triggered TPDO can remain
         * cached for >2^31 us, beyond signed timestamp-ordering range. Without
         * filtering first, that stale TPDO can outrank a fresh zero SDO. */
        const bool tpdo_recent=m->fb_seen && amr_time_reached(now,m->last_fb) &&
            amr_time_diff(now,m->last_fb)<AMR_MOTOR_STOP_SAMPLE_TTL_US;
        const bool sdo_recent=m->velocity_sdo_seen && amr_time_reached(now,m->last_velocity_sdo) &&
            amr_time_diff(now,m->last_velocity_sdo)<AMR_MOTOR_STOP_SAMPLE_TTL_US;
        const bool use_sdo=sdo_recent && (!tpdo_recent ||
            (int32_t)(m->last_velocity_sdo-m->last_fb)>0);
        const amr_time_us_t velocity_at=use_sdo?m->last_velocity_sdo:m->last_fb;
        const int64_t velocity=use_sdo?m->velocity_sdo:m->velocity;
        const bool target_fresh=m->target_cmd_seen &&
            amr_time_reached(m->last_target_cmd,m->stop_at+1u) &&
            amr_time_reached(now,m->last_target_cmd) &&
            amr_time_diff(now,m->last_target_cmd)<AMR_MOTOR_STOP_SAMPLE_TTL_US;
        const bool velocity_fresh=(use_sdo || tpdo_recent) &&
            amr_time_reached(velocity_at,m->stop_at+1u);
        if (target_fresh && m->target_cmd==0 && velocity_fresh &&
            velocity>=-AMR_MOTOR_STOP_SPEED_RAW && velocity<=AMR_MOTOR_STOP_SPEED_RAW) {
            m->stop_req = false;
            (void)fault_set(m, FAULT_BIT_MOTOR_STOP_UNCONFIRMED, false);
            break;
        }
        }
        if (amr_time_diff(now, m->stop_at) < AMR_MOTOR_STOP_WAIT_US) {
            break;
        }
        m->stop_tries++;
        if (m->stop_tries < AMR_MOTOR_STOP_TRIES) {
            m->stop_phase = 0u;                 /* 重发 */
            break;
        }
        m->stop_phase = 2u;                     /* 升级：撤销使能 */
        m->stop_at    = now;
        break;

    case 2u:
        /* ③ CiA402 撤销使能：0x6040 = 0x0006（Shutdown）。
              ⚠️ 这是"最后一个能劝住它的手段" —— 再往下就没有了。 */
        if (!m->stop_sdo) {
            if (amr_canopen_sdo_write_u32(node, AMR_MOTOR_OBJ_CONTROLWORD, 0u,
                                          0x0006u, 2u, now) == AMR_OK) {
                m->stop_sdo        = true;
                m->stop_at         = now;
                m->stop_shutdown_n++;   /* 记录：本层真的撤了使能 */
            }
            break;
        }
        if (amr_time_diff(now, m->stop_at) < AMR_MOTOR_STOP_WAIT_US) {
            break;
        }
        m->stop_phase = 3u;
        break;

    default:
        /* ④ **"我尽力了"的终点**：必须是可上报的故障，而不是一个静默的重试循环。
              有了它，上层才能区分"停住了"与"发过命令了"。 */
        m->stop_sdo = false;
        (void)fault_set(m, FAULT_BIT_MOTOR_STOP_UNCONFIRMED, true);
        m->stop_req = false;
        break;
    }
}

/* ------------------------------------------------------------------ */
/* 健康监测                                                            */
/* ------------------------------------------------------------------ */

static void health_update(motor_rt_t *m, uint8_t node, amr_time_us_t now)
{
    /* --- 在线判定：见 AMR_MOTOR_ALIVE_TIMEOUT_US 的说明 --- */
    if (!m->alive_seen) {
        m->online = false;
        /* 还没收到过任何响应 ⇒ 给一段宽限再判离线。
           ⚠️ 不能一上电就判离线 —— 那时驱动器可能还没起来，会造出开机假故障。 */
        if (amr_time_diff(now, m->started_at) > AMR_MOTOR_START_GRACE_US) {
            (void)fault_set(m, FAULT_BIT_MOTOR_OFFLINE, true);
        }
    } else {
        const bool on = (amr_time_diff(now, m->last_alive) < AMR_MOTOR_ALIVE_TIMEOUT_US);

        m->online = on;
        (void)fault_set(m, FAULT_BIT_MOTOR_OFFLINE, !on);
        if (!on && (m->state == AMR_MOTOR_ST_READY)) {
            /* 看不到它就别继续驱动它 —— 朝安全方向猜。
               ⚠️ **必须限流**：本函数跑在 1 ms 任务里，不限流就是 1000 帧/s × 2 台。 */
            if (amr_time_diff(now, m->zero_at) >= AMR_MOTOR_ZERO_REPEAT_US) {
                (void)amr_canopen_send_target(node, 0);
                m->zero_at = now;
            }
        }
    }

    /* --- READY 之后轮询状态字：故障位只在 SDO 通道（§4.1） --- */
    if (m->state == AMR_MOTOR_ST_READY || m->state == AMR_MOTOR_ST_WALK_RELEASED) {
        status_poll_run(m, node, now);
    }
}

/* ------------------------------------------------------------------ */
/* CANopen 上行回调                                                    */
/* ------------------------------------------------------------------ */

static void on_feedback(uint8_t node, const amr_canopen_feedback_t *fb,
                        amr_time_us_t now)
{
    motor_rt_t *m = rt_of_node(node);

    if (m == NULL) {
        return;
    }
    /* ⚠️ 原样存，**不取反**：镜像只作用在下发的指令上（§6.2） */
    m->position_inc = fb->position_inc;
    m->velocity     = fb->velocity;
    m->last_fb      = now;
    /* 收到过反馈 ≠ 只是"活"：它还决定了里程计**能不能开始推**
       （位置是绝对值，第一帧之前那些 0 不是位置）。 */
    m->fb_seen      = true;
    mark_alive(m, now);
}

static void on_heartbeat(uint8_t node, uint8_t state, amr_time_us_t now)
{
    motor_rt_t *m = rt_of_node(node);

    (void)state;   /* 本版只用"来过"这一事实；state 的分级留给故障策略 */

    if (m != NULL) {
        /* ⚠️ 心跳**只是**活性的一种来源（实测这四台根本不发心跳），
           所以它不再单独决定在线与否，只记下"来过"。 */
        m->hb_seen = true;
        mark_alive(m, now);
    }
}

static void on_emcy(uint8_t node, const uint8_t data[8], amr_time_us_t now)
{
    motor_rt_t *m = rt_of_node(node);

    (void)data;
    (void)now;

    if (m != NULL) {
        (void)fault_set(m, FAULT_BIT_MOTOR_EMCY, true);
    }
}

static const amr_canopen_listener_t s_listener = {
    on_feedback,
    on_heartbeat,
    on_emcy,
    NULL            /* on_sdo_done：本层用轮询 sdo_state，不需要回调 */
};

/* ------------------------------------------------------------------ */
/* 对外接口                                                            */
/* ------------------------------------------------------------------ */

amr_rc_t amr_motor_init(void)
{
    memset(&s_lift_audit,0,sizeof(s_lift_audit));lift_audit_reset();
    memset(&s_rotate_audit,0,sizeof(s_rotate_audit));rotate_audit_reset();
    s_lift_target_poll=false;
    s_rotate_target_poll=false;
    s_velocity_poll = false;
    s_position_poll = false;
    (void)memset(s_rt, 0, sizeof(s_rt));
    amr_canopen_set_listener(&s_listener);
    return AMR_OK;
}

void amr_motor_walk_estop(bool active,uint32_t epoch,amr_time_us_t now)
{
    for(unsigned r=AMR_MOTOR_WALK_LEFT;r<=AMR_MOTOR_WALK_RIGHT;++r){
        motor_rt_t *m=&s_rt[r];
        if(!m->started){continue;}
        if(active && !m->walk_inhibit){
            m->walk_inhibit=true;m->walk_released=false;
            m->walk_release_ack=m->walk_release_write=false;m->walk_release_tries=0;
            m->walk_recovery_epoch=epoch;m->walk_stop_at=now;
            if(m->stop_sdo && !m->sdo_pending){
                /* Drain the previous stop verifier's write before polling takes
                 * ownership; never leave a completed SDO occupying its slot. */
                m->sdo_pending=true;m->poll_obj=AMR_MOTOR_OBJ_CONTROLWORD;
            }
            m->stop_req=false;
            (void)amr_canopen_send_target(role_to_node((amr_motor_role_t)r),0);
        }else if(!active && m->walk_inhibit && m->walk_released &&
                 !m->sdo_pending && epoch!=m->walk_recovery_epoch){
            m->walk_inhibit=false;m->walk_released=false;
            m->stop_req=false;motor_restart_rt(m,now);
        }
    }
}

amr_rc_t amr_motor_start(uint32_t role_mask, amr_time_us_t now)
{
    unsigned r;

    if (role_mask == 0u) {
        return AMR_ERR_PARAM;
    }

    /* 先整体校验再动手：半个掩码生效比整体拒绝更难查 */
    for (r = 0u; r < (unsigned)AMR_MOTOR_ROLE_COUNT; r++) {
        if ((role_mask & (1u << r)) == 0u) {
            continue;
        }
        if (!role_is_enabled((amr_motor_role_t)r)) {
            /* node3/4 的通道未实测（§6 第 5 项）⇒ 明确拒绝，
               而不是"先跑起来看看"。举升/托盘乱动比不动更危险。 */
            return AMR_ERR_PARAM;
        }
        if(s_rt[r].walk_inhibit){return AMR_ERR_NOT_READY;}
    }

    for (r = 0u; r < (unsigned)AMR_MOTOR_ROLE_COUNT; r++) {
        motor_rt_t *m = &s_rt[r];

        if ((role_mask & (1u << r)) == 0u) {
            continue;
        }

        /* ⚠️ 只清"序列与诊断"，**保留心跳状态**（hb_seen / last_hb）。
           心跳是**驱动器的事实**，不是本次启动的产物 —— 一并 memset 掉会把
           已经在上报的驱动器当成"从未见过"，白白多等一个 10 s 宽限期，
           表现就是"启动后十几秒什么都不发生"。 */
        m->started      = true;
        if(r==(unsigned)AMR_MOTOR_LIFT){lift_audit_reset();}
        m->state        = AMR_MOTOR_ST_PROBING;
        m->velocity_sdo_seen = false;
        m->started_at   = now;
        m->verify_fail  = 0u;
        m->sdo_fail     = 0u;
        m->status_word  = 0u;
        m->sw_seen = false;
        m->last_sw = 0u;
        m->mode_actual  = 0;
        m->position_inc = 0;
        m->velocity     = 0;
        m->faults       = FAULT_BIT_NONE;   /* 离线位由 health_update 按心跳重判 */
        seq_enter(m, 0u, now);
    }
    return AMR_OK;
}

amr_rc_t amr_motor_restart(amr_motor_role_t role, amr_time_us_t now)
{
    if((unsigned)role>=(unsigned)AMR_MOTOR_ROLE_COUNT){return AMR_ERR_PARAM;}
    motor_rt_t *m = &s_rt[role];

    if (!role_is_enabled(role) || !m->started) {
        return AMR_ERR_PARAM;
    }
    if(m->walk_inhibit){return AMR_ERR_NOT_READY;}

    motor_restart_rt(m, now);
    return AMR_OK;
}

void amr_motor_update(amr_time_us_t now)
{
    unsigned r;

    for (r = 0u; r < (unsigned)AMR_MOTOR_ROLE_COUNT; r++) {
        motor_rt_t *m = &s_rt[r];
        uint8_t     node;

        if (!m->started) {
            continue;
        }

        node = role_to_node((amr_motor_role_t)r);
        /* Drain the existing sequence SDO, then stop initial enable progression
         * even when ESTOP was already held at boot. Polling owns SDO thereafter. */
        if(m->walk_inhibit && m->state!=AMR_MOTOR_ST_WALK_RELEASED){
            if(m->sdo_pending){
                const amr_canopen_sdo_state_t state=amr_canopen_sdo_state(node);
                if(state==AMR_CO_SDO_DONE || state==AMR_CO_SDO_ERROR){
                    if(m->state==AMR_MOTOR_ST_PROBING){seq_finish_sdo(m,node,now);}
                    else{status_poll_finish(m,node,now);}
                }
                if(m->sdo_pending){continue;}
            }
            m->state=AMR_MOTOR_ST_WALK_RELEASED;
        }
        health_update(m, node, now);
        if(!m->walk_inhibit){stop_verify_run(m, node, now);}
        else if(amr_time_diff(now,m->zero_at)>=AMR_MOTOR_ZERO_REPEAT_US){
            (void)amr_canopen_send_target(node,0);m->zero_at=now;
        }
        if(m->walk_inhibit && !m->walk_released &&
           amr_time_diff(now,m->walk_stop_at)>=10000000u){
            (void)fault_set(m,FAULT_BIT_MOTOR_STOP_UNCONFIRMED,true);
        }

        if (m->state != AMR_MOTOR_ST_PROBING) {
            continue;
        }

        /* 驱动器还没冒过泡就先不发 SDO —— 否则白等三次超时（约 150 ms/对象）。
           ⚠️ 判据是 **alive_seen**（任何响应），不是心跳：实测这四台不发心跳，
              按心跳等会白坐十几秒。宽限期一过就照发，由 SDO 自己回答在不在。 */
        if (!m->alive_seen && (amr_time_diff(now, m->started_at) <= AMR_MOTOR_START_GRACE_US)) {
            continue;
        }

        seq_run(m, node, now);
    }
}

amr_rc_t amr_motor_set_target(amr_motor_role_t role, int32_t value)
{
    /* 参数错与状态错要分开报：把"这个角色本版不支持"报成 NOT_READY，
       会让调用方以为"等一会就好了"，一直重试一个永远不会成立的条件。 */
    if (!role_is_enabled(role)) {
        return AMR_ERR_PARAM;
    }
    if(s_rt[role].walk_inhibit && value!=0){return AMR_ERR_NOT_READY;}
    if (s_rt[role].state != AMR_MOTOR_ST_READY &&
        !(value==0 && s_rt[role].state==AMR_MOTOR_ST_WALK_RELEASED)) {
        /* 给没使能的驱动器发目标值：它不会执行，却会让上层以为"指令已下达"。
           宁可报 NOT_READY，让上层看得见。 */
        return AMR_ERR_NOT_READY;
    }
    /* ★ 2026-10-09：**下发非零命令 = 取消"停止验证"**。
       stop_verify 只在"进入停止"时登记，可一旦上层随即又下令运动
       （bench 往复换向、或限位瞬时抖动后下一拍恢复），它却不知道取消，
       继续等"速度归 0"，7.5 s 后误判"停不下来" ⇒ 写 0x0006 撤使能 ✗
       （实测掉使能正是它：`stopsh` 计数 +1，位置固定在换向/抖动后 ~7.5 s 处）。
       ⇒ 非零命令意味着"停止"的需求已作废，stop_req 必须撤。 */
    if (value != 0) {
        s_rt[role].stop_req   = false;
        s_rt[role].stop_phase = 0u;
    }
    return amr_canopen_send_target(amr_motor_node_of(role), value);
}

amr_rc_t amr_motor_set_walk_targets(const int32_t values[2])
{
    const amr_motor_role_t roles[2] = {AMR_MOTOR_WALK_LEFT, AMR_MOTOR_WALK_RIGHT};
    if (values == NULL) { return AMR_ERR_PARAM; }
    for (unsigned i = 0u; i < 2u; ++i) {
        if (!role_is_enabled(roles[i])) { return AMR_ERR_PARAM; }
        if (s_rt[roles[i]].walk_inhibit && values[i]!=0) { return AMR_ERR_NOT_READY; }
        if (s_rt[roles[i]].state != AMR_MOTOR_ST_READY &&
            !(values[i]==0 && s_rt[roles[i]].state==AMR_MOTOR_ST_WALK_RELEASED)) { return AMR_ERR_NOT_READY; }
    }
    for (unsigned i = 0u; i < 2u; ++i) {
        if (values[i] != 0) {
            s_rt[roles[i]].stop_req = false;
            s_rt[roles[i]].stop_phase = 0u;
        }
    }
    return amr_canopen_send_target_pair(amr_motor_node_of(roles[0]), values[0],
                                       amr_motor_node_of(roles[1]), values[1]);
}

unsigned amr_motor_all_stop(void)
{
    unsigned r;
    unsigned sent = 0u;

    for (r = 0u; r < (unsigned)AMR_MOTOR_ROLE_COUNT; r++) {
        if (!s_rt[r].started) {
            continue;
        }
        if (amr_canopen_send_target(role_to_node((amr_motor_role_t)r), 0) == AMR_OK) {
            sent++;
        }
    }
    return sent;
}

void amr_motor_read_status(amr_motor_role_t role, amr_motor_status_t *out)
{
    const motor_rt_t *m = &s_rt[role];

    if (out == NULL) {
        return;
    }

    out->state        = m->state;
    out->online       = m->online;
    out->status_word  = m->status_word;
    out->sw_seen = m->sw_seen;
    out->last_sw = m->last_sw;
    out->walk_release_inhibited=m->walk_inhibit;
    out->walk_release_verified=m->walk_released && m->walk_inhibit;
    out->velocity_sdo_seen = m->velocity_sdo_seen;
    out->velocity_sdo = m->velocity_sdo;
    out->last_velocity_sdo = m->last_velocity_sdo;
    out->velocity_sdo_reads = m->velocity_sdo_reads;
    out->velocity_sdo_errors = m->velocity_sdo_errors;
    out->position_sdo_seen=m->position_sdo_seen;
    out->position_sdo=m->position_sdo;
    out->last_position_sdo=m->last_position_sdo;
    out->position_sdo_reads=m->position_sdo_reads;
    out->position_sdo_errors=m->position_sdo_errors;
    memcpy(out->tpdo2_config, m->tpdo2_config, sizeof(out->tpdo2_config));
    out->tpdo2_config_valid = m->tpdo2_config_valid;
    out->op_lost_n    = m->op_lost_n;
    out->err_code     = m->err_code;
    out->digital_in   = m->digital_in;
    {
        unsigned i;
        for (i = 0u; i < 5u; i++) {
            out->din_func[i] = m->din_func[i];
        }
    }
    out->ctrl_word       = m->ctrl_word;
    out->stop_shutdown_n = m->stop_shutdown_n;
    out->stop_pending = m->stop_req;
    out->target_cmd   = m->target_cmd;
    out->target_cmd_seen=m->target_cmd_seen;
    out->last_target_cmd=m->last_target_cmd;
    out->mode_actual  = m->mode_actual;
    out->position_inc = m->position_inc;
    out->velocity     = m->velocity;
    out->last_alive   = m->last_alive;
    out->last_fb      = m->last_fb;
    out->fb_seen      = m->fb_seen;
    out->hb_seen      = m->hb_seen;
    out->verify_fail  = m->verify_fail;
    out->sdo_fail     = m->sdo_fail;
    out->faults       = m->faults;
}

fault_bitmap_t amr_motor_get_fault(void)
{
    unsigned r;
    fault_bitmap_t all = FAULT_BIT_NONE;

    for (r = 0u; r < (unsigned)AMR_MOTOR_ROLE_COUNT; r++) {
        if (s_rt[r].started) {
            all |= s_rt[r].faults;      /* 未启动的角色不参与聚合 */
        }
    }
    return all;
}

void amr_motor_on_enter_safe(void)
{
    (void)amr_motor_all_stop();
}
