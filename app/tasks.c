/**
 * @file    tasks.c
 * @brief   按 interfaces/task_table.h 创建全部任务，并上报栈水位。
 *
 * ===========================================================================
 * 骨架阶段的定位
 * ===========================================================================
 *
 * 这一版建立的是**骨架**：任务的周期、优先级、栈、看门狗上报都已经是真的，
 * 但绝大多数任务的业务内容是空的（见 task_tick 里的 TODO 映射）。
 *
 * 这样做是有意的：把"节奏与资源"先固定下来，可以让一级看门狗和栈监控
 * **立刻开始工作**，而不是等业务写完再回头验证调度。骨架阶段就能发现
 * "某个任务栈开小了""优先级排布导致某任务被饿死"这类问题，
 * 比在业务塞满之后发现要便宜得多。
 *
 * ===========================================================================
 * 栈的静态分配：为什么用"池 + 切分"
 * ===========================================================================
 *
 * xTaskCreateStatic 要求栈大小是**编译期常量**，而任务表里的 stack_words
 * 是运行期读出来的。若为每个任务单独声明数组，就得把数字抄第二遍 ——
 * 那正是本表要消除的重复。
 *
 * 折中：开一块大小精确的池（AMR_TASK_STACK_TOTAL_WORDS），启动时按表的
 * 顺序切分。池的总量无法由编译器自动推导，因此由单测断言它与表一致
 * （tests/unit/test_task_table.c）。
 *
 * 切分只在启动时发生一次、永不释放，所以不存在碎片问题。
 */

#include "tasks.h"

#include "FreeRTOS.h"
#include "task.h"

#include <stdio.h>

#include "amr_types.h"
#include "bms_hold.h"
#if defined(AMR_ENABLE_BMS_TCP) && AMR_ENABLE_BMS_TCP
#include "bms_task.h"
#endif
#include "log_service.h"
#include "net.h"
#include "shutdown.h"
#include "status_led.h"
#include "supervisor.h"
#include "task_table.h"
#include "watchdog_if.h"
#include "watchdog.h"
#include "../config/startup_boot_config.h"
#if AMR_OTA_APP
#include "ota_trial_board.h"
#endif
#if AMR_OTA_UPLOAD_INTEGRATION
#include "ota_maintenance_board.h"
#endif
#include "watchdog_service.h"
#include "trace_history.h"
#include "stm32f4xx.h"
#include "host_link.h"
#include "state_snapshot.h"
#if defined(AMR_ENABLE_STARTUP_SUPERVISOR) && AMR_ENABLE_STARTUP_SUPERVISOR
#include "startup_supervisor.h"
#if AMR_ENABLE_VELOCITY_TOPICS
#include "mechanism_topics.h"
#include "velocity_topics.h"
#endif
#endif

#ifdef AMR_ENABLE_MICROROS
#include "microros_task.h"
#endif

#include "ethernetif.h"

#include "can_bus.h"
#include "safety_channel.h"
#include "safety_io.h"
#include "safety_supervisor.h"
#include "safety_status.h"
#include "bms_motion_guard.h"

/* L1~L4 的正式实现（2026-10-08 接入） */
#include "canopen.h"
#include "chassis_control.h"
#include "cmd_snapshot.h"
#include "mechanism_control.h"
#include "mechanism_status.h"
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
#include "rotate_runtime.h"
#include "rotate_config.h"
#include "rotate_board.h"
#endif
#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
#include "lift_runtime.h"
#include "lift_config.h"
#include "lift_autohome.h"
#if defined(AMR_ENABLE_LIFT_JOG_BENCH) && AMR_ENABLE_LIFT_JOG_BENCH
#include "lift_jog_board.h"
#endif
#endif

/* ------------------------------------------------------------------ */
/* ADR-0002 顶升上电自动 HOME                                          */
/*                                                                     */
/* 与 jog bench 互斥：jog bench 会整体接管 requested_target，           */
/* 自动 HOME 再插一脚就会出现"两个主人抢同一台执行器"。                  */
/*                                                                     */
/* ⚠️ AMR_LIFT_AUTOHOME_GATE 是**闸门 A 的占位**：                       */
/*    0 = 未做本地人工确认 ⇒ 即便其它条件全齐也**不动**（安全默认）。      */
/*    1 = 已确认（阶段 C 会换成运行时标志，由本地窗口点击置位）。          */
/* ------------------------------------------------------------------ */
#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
#  if defined(AMR_ENABLE_LIFT_JOG_BENCH) && AMR_ENABLE_LIFT_JOG_BENCH
#    define AMR_LIFT_AUTOHOME 0
#  else
#    define AMR_LIFT_AUTOHOME 1
#  endif
#  ifndef AMR_LIFT_AUTOHOME_GATE
#    define AMR_LIFT_AUTOHOME_GATE 0
#  endif
#else
#  define AMR_LIFT_AUTOHOME 0
#endif
#include "drive_status.h"
#include "drive_odometry.h"
#if AMR_ENABLE_ODOM_GAP_BENCH
#include "odom_gap_bench.h"
#endif
#if defined(AMR_ENABLE_WHEEL_TRACE) && AMR_ENABLE_WHEEL_TRACE
#include "wheel_trace.h"
#include "stop_timing.h"
#endif
#include "motion_control.h"
#include "motor_device.h"
/* 灯带：dmx_device 组帧（纯逻辑）+ dmx_link 发波形（USART3 + Break/MAB） */
#include "dmx_device.h"
#include "dmx_link.h"

#include <string.h>

#include "log_service.h"

/* ------------------------------------------------------------------ */
/* 编译期核对                                                          */
/*                                                                     */
/* 优先级必须落在调度器允许的范围内。放一条最便宜的静态断言在这里，     */
/* 让"表里写了个 9"这类错误在编译期暴露，而不是等到运行期 configASSERT   */
/* 在某个任务创建时炸掉 —— 那时已经建了一半任务，现场更乱。             */
/* ------------------------------------------------------------------ */

#if (AMR_PRIO_MAX_USED >= configMAX_PRIORITIES)
#error "task_table.h 中的优先级超出 configMAX_PRIORITIES"
#endif

/* ------------------------------------------------------------------ */
/* 静态存储                                                            */
/* ------------------------------------------------------------------ */

/** 任务控制块：大小固定，可以开数组。 */
static StaticTask_t s_tcb[AMR_WD_COUNT];

/** 栈池：启动时按任务表顺序切分，只切一次、永不释放。 */
/* CPU-only FreeRTOS stacks can use CCM; ETH DMA and LwIP cannot. Moving this
 * 26 KB pool frees DMA-reachable SRAM for the micro-ROS static entity pools. */
static StackType_t s_stack_pool[AMR_TASK_STACK_TOTAL_WORDS]
    __attribute__((section(".ccmram"), aligned(8)));

/** 任务句柄，按表下标存放，供栈水位上报使用。 */
static TaskHandle_t s_handle[AMR_WD_COUNT];

/** 诊断输出的限流基准（只有 DiagnosisTask 会用到）。 */
static TickType_t   s_diag_last_print;

/** 状态灯心跳的翻转基准（只有 DiagnosisTask 会用到）。 */
static TickType_t   s_led_last_toggle;

/**
 * 已见到过 Heartbeat 的电机位图：bit(n-1) = node n。
 *
 * **只增不减**：它是"上电以来这台电机露过面吗"，不是"它现在在线吗"。
 * 在线判定需要超时窗口，而 node1/2（行走）**静止时完全沉默**
 * （`docs/can-protocol.md` §5），一刀切的超时会把它们误判成离线 ——
 * 那属于 `motor_device`（里程碑 M4），这里只回答"接线通不通"。
 */
static uint8_t      s_can_hb_mask;

/**
 * ⚠️ CAN bring-up 观测（**临时，不是长期功能**）。
 *
 * 由来：2026-10-08 台架上"板上只收到 8 帧、分析仪看到 51 帧"，而窄滤波
 * 让"我没听"和"它没说"看起来一样。这里的直方图 + EMCY 记录是为了
 * **不依赖分析仪就能看清总线上有什么**，特别是驱动器在报的故障码。
 *
 * 槽位只有 8 个：bring-up 时关心的是"谁是常客"，不是"谁出现过一次"。
 * 装不下时顶掉计数最少的那个（见 can_hist_bump）。
 * bring-up 结束后应连同 can_bus.c 的 AMR_CAN_ACCEPT_ALL 一起删掉。
 */
#define AMR_CAN_HIST_SLOTS   8u

static struct {
    uint32_t id;
    uint32_t n;        /**< 当前统计窗口内的帧数；打印后清零 ⇒ 显示的是"每秒频率" */
} s_can_hist[AMR_CAN_HIST_SLOTS];

/** 最近一条 EMCY 的 COB-ID 与完整载荷（错误码就在前两个字节）。 */
static struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  d[AMR_CAN_DLC_MAX];
} s_can_emcy;

static bool s_can_emcy_seen;

/** 最近一帧 `0x70x` 的原始载荷 —— 用来回答"这四台到底在发什么"。 */
static struct {
    uint32_t id;
    uint8_t  dlc;
    uint8_t  d[AMR_CAN_DLC_MAX];
} s_can_hb_last;

static bool s_can_hb_last_seen;

/** NMT Start 的一次性发送状态：0=未发 1=已发成功 2=发送失败。 */
static uint8_t s_can_nmt_state;

/** NMT Start 是否已尝试（避免每拍重发）。 */
static bool s_can_nmt_tried;

/** 上一次发 SYNC 的时刻（tick）。 */
static TickType_t s_can_sync_last;

/** 已发出的 SYNC 帧数（诊断用）。 */
static uint32_t s_can_sync_count;

/**
 * 每台电机最近一次 TPDO2 反馈（下标 = node-1）。
 *
 * ⚠️ 长度这里写成字面量 4：本文件把 CAN 的宏**集中放在静态区之后**（靠近
 *    使用处），所以 `AMR_CAN_TPD2_NODES` 在这一行还不可见。两者的一致性
 *    由下方紧跟宏定义的一条 `_Static_assert` 在**编译期**核对 —— 这样既不
 *    把常量抄两遍，也不会在将来节点数变化时悄悄失配。
 */
static struct {
    int32_t pos_inc;   /**< 实际位置，inc        */
    int32_t spd_raw;   /**< 实际速度，原始字段值 */
    bool    seen;      /**< 本秒内是否收到过     */
} s_can_tpd2[4u];

/**
 * ⚠️ **静态区之上必须有它要用到的宏。**
 *
 * 本文件把 CAN 的常量宏集中放在 `canopen_tick` 之前（那里离使用处近），
 * 而静态区在更上面 —— 于是**任何文件作用域的对象**（数组长度、初值、
 * 结构体里的索引）如果引用了下面的宏，都会得到
 * `'XXX' undeclared here (not in a function)`。
 *
 * 已经踩过两次（`AMR_CAN_TPD2_NODES`、`AMR_CAN_IDX_*`），所以规则写在这里：
 * **静态区要用到的常量，就定义在静态区之上**，不要图"集中"往下挪。
 */

/* 要读写的对象（索引见 can-protocol.md 附录 A.1） */
#define AMR_CAN_IDX_CONTROLWORD 0x6040u   /**< 控制字，U16（取值见下） */
#define AMR_CAN_IDX_STATUSWORD  0x6041u   /**< 状态字，U16（位定义见附录 A.2） */
#define AMR_CAN_IDX_MODE        0x6060u   /**< 工作模式（**请求值**），**I8** */
#define AMR_CAN_IDX_TGT_VEL     0x60FFu   /**< 目标速度，**I32**（本车指令用的就是它） */

/* 只读的"现场"量 —— 用来分辨"驱动器在使劲但没动"和"根本没理指令" */
#define AMR_CAN_IDX_MODE_ACTUAL 0x6061u   /**< **实际生效**的模式，I8 —— `0x6060` 只算"请求" */
#define AMR_CAN_IDX_POS         0x6063u   /**< 实际位置，I32，inc（附录 A.1） */
#define AMR_CAN_IDX_VEL_ACTUAL  0x606Cu   /**< 实际速度，I32（⚠️ 附录 A.1 **未列**，当探针用） */
#define AMR_CAN_IDX_CURRENT     0x6078u   /**< 实际电流，I16，Ap（附录 A.1） */
#define AMR_CAN_IDX_POLARITY    0x607Eu   /**< 运行极性翻转，U8：`0` 逆时针为正 / `1` 顺时针为正 */
#define AMR_CAN_IDX_ACCEL       0x6083u   /**< 梯形加速度，U32，**rps/s**（附录 A.1） */
#define AMR_CAN_IDX_DECEL       0x6084u   /**< 梯形减速度，U32，**rps/s** */

/**
 * 梯形加减速的写入值：**100 rps/s**。
 *
 * ⚠️ 这个数不是编的 —— 手册附录 A.4 给了它的报文范例：
 *    `0x6083 = 100 rps/s` ⇒ `23 83 60 00 6E A3 01 00` ⇒ **0x0001A36E = 107,374**
 *    ⇒ 标度 = **1 rps/s = 1073.74**。照抄手册的值，不自己定标度。
 *
 * ⚠️ 为什么要写它（本项目最贵的一条实测）：驱动器里 **`0x6083` 存的是 0**。
 *    模式 3（速度模式）下它要靠这个加速度**爬到**设定值 ⇒ **acc = 0 就永远
 *    爬不起来**：速度恒 0，而状态字照旧说"目标未达到"。
 *    ⇒ **"驱动器接受了指令"与"驱动器能动"是两件事**，
 *      中间还隔着一条"它有没有能力执行"的参数。
 */
#define AMR_CAN_RAMP_RPS_X100   107374u

/* 控制字 `0x6040` 的取值：附录 A.1 给了首尾两个，中间那级按 CiA402 补 */
#define AMR_CAN_CW_RELEASE      0x0006u   /**< 松轴：Shutdown → "准备好"（**关门方向**） */
#define AMR_CAN_CW_SWITCH_ON    0x0007u   /**< 上电：Switch on → "已上电" */
#define AMR_CAN_CW_LOCK         0x000Fu   /**< 锁轴：Enable operation → "运行使能" */

/**
 * ⚠️ **CiA402 位 4「新设定值」（`0x0010`）—— 速度模式下不置这一位，驱动器不会动。**
 *
 * 这条是本项目**实测撞出来的**，而且是全套现象的唯一自洽解释：
 *   实际模式 `0x6061 = 3` ✓、`OP_EN` ✓、`0x60FF = 52429` 写入被接受 ✓，
 *   可轮子就是不动 —— 因为 `0x6040 = 0x0F` 里**没有 bit4**，
 *   驱动器只是"使能着"，**从没被告知"去取这个新速度"**。
 *
 * 旁证在手册自己的表里：附录 A.1 中本车**运动**用的控制字是 `0x2F→0x3F`
 * —— **都含 bit4**；而使能的 `0x0F` 不含。**"手册列了值"要连哪一位一起看。**
 */
#define AMR_CAN_CW_NEWSP        0x0010u   /**< 新设定值（bit4） */
#define AMR_CAN_CW_RUN          0x001Fu   /**< 锁轴 + 新设定值 = 按 `0x60FF` 跑 */

/* 工作模式 `0x6060` 的取值 */
#define AMR_CAN_MODE_VELOCITY   3         /**< 速度模式：走驱动器自己的斜坡 `0x6083/84` */
#define AMR_CAN_MODE_VEL_IMMED  (-3)      /**< **立即速度**：不经过斜坡，设值即刻生效 */

/* 状态字 `0x6041` 里要判断的四位（附录 A.2 + CiA402 状态机） */
#define AMR_CAN_SW_READY        (1u << 0) /**< 就绪 */
#define AMR_CAN_SW_SWITCHED_ON  (1u << 1) /**< 上电（出力级已打开）—— **中间态** */
#define AMR_CAN_SW_OP_ENABLED   (1u << 2) /**< **运行使能** —— 这一位起来才算使能完成 */
#define AMR_CAN_SW_FAULT        (1u << 3) /**< **故障** */

/** 脚本里一步做什么。 */
#define AMR_SDO_OP_UP   0u   /**< 上传 = 读 */
#define AMR_SDO_OP_DN   1u   /**< 下载 = 写 */
#define AMR_SDO_OP_WAIT 2u   /**< 等一段时间（`value` = 毫秒）—— 给"持续 N 秒"用 */
#define AMR_SDO_OP_WAIT_ENABLED 3u /**< **等到两台真的进 `OP_EN`**（`value` = 超时 ms） */
#define AMR_SDO_OP_RPDO3 4u        /**< 发一帧 RPDO3（`node` = 节点，`value` = 速度）*/

/** 台架首转的时长与轮次。 */
/**
 * **台架运动实验开关：默认关闭。**
 *
 * ⚠️ 这一条必须默认 0，理由不是洁癖：把它留着开，**每次上电都会让两台轮子转
 *    约 5 分钟**（4 轮 × 75 秒）—— 台架上无所谓，可这版固件一旦跑到地面上，
 *    "开机即原地转"就是个真实隐患。
 * ⇒ **能确认的（读状态、使能）默认开；会动的默认关。**
 *    要做实验时改回 1，做完改回 0 —— 与 `s_od_probe_done` 同一套"显式开关"思路。
 */
#define AMR_BRINGUP_MOTION_TEST  0

#define AMR_CAN_BRINGUP_HOLD_MS  75000u  /**< 每轮持续转 **75 秒**（4 轮 ≈ 5 分 12 秒） */
#define AMR_CAN_BRINGUP_GAP_MS   3000u   /**< 每轮之间停 3 秒 */
#define AMR_CAN_BRINGUP_ENABLE_WAIT_MS 5000u /**< 等"真的使能"的上限 */
#define AMR_CAN_BRINGUP_STEP_GAP_MS    500u  /**< 使能**逐级之间**的间隔（见下） */

/**
 * **当前正在调试的那一台**（脚本、回读清单、`[mot]` 行全都取它）。
 *
 * ⚠️ 收成一个宏是被实测逼的：先前节点号散在三处（脚本 / 回读清单 / 打印），
 *    换一台时要改三处 —— 而**漏改一处不会报错，只会给出"看着像故障"的读数**：
 *    日志里 `582*4` 说明 node2 一直在正常应答，可 `[mot]` 行全是 `--`，
 *    因为那行还在读 node1 的槽位。**同一件事有三个出处，就一定会有一处不同步。**
 *
 * ⚠️ 换台时**只需改这一个数**；脚本里速度的符号要**手动取反**
 *    （两台镜像安装，"前进"的符号相反，见下面的首转说明）。
 */
#define AMR_DEBUG_NODE  1u

/**
 * 首转用的指令幅值：**10 rpm**（`10 × 17,476.3 ≈ 174,763`）。
 *
 * ⚠️ 取值理由被实测修正过一次：起初取 **3 rpm / 3 秒**（≈1/6 转），
 *    逻辑是"最小可见" —— 结果**数据证明它转了、人眼却看不见**：
 *    反馈里位置持续变化、速度跟踪到 2% 以内，可现场什么都看不出来。
 *    ⇒ **"能确认"和"能看见"是两件事**：验证靠数据，观察要靠足够的时长与转速。
 *    现在 10 rpm ≈ **1 转 6 秒**，肉眼清楚；仍远低于 §2.1 的幅值上限
 *    `717,088`（= 41 rpm），也低于 `maxVel`。
 */
#define AMR_CAN_BRINGUP_RPM_RAW  174763

/** 每一步的结果。 */
#define AMR_SDO_RES_NONE     0u   /**< 还没执行到 */
#define AMR_SDO_RES_SENT     1u   /**< 已发出，等响应 */
#define AMR_SDO_RES_BLOCKED  2u   /**< **被写闸挡住，根本没发** */
#define AMR_SDO_RES_TIMEOUT  3u   /**< 发了但没等到响应（**节点不回 SDO**） */

/**
 * bring-up 的 SDO **脚本**：一次一步，按序执行。
 *
 * ⚠️ 这是本工程**第一次往总线写数据** —— 所以每一步是读还是写都写在脚本里，
 *    看得见；而**凡是写，都要先过 `sdo_write_allowed()` 那道闸**。
 *
 * 前六步只读，把"使能之后会变成什么"钉死：
 *
 *   0x6041 状态字    —— 有没有故障、有没有使能
 *   0x6060 工作模式  —— **决定"使能之后会不会动"**
 *   0x60FF 目标速度  —— **决定"使能之后往哪动、多快"**
 *
 * ⚠️ 后两项是使能的**前置条件**，不是锦上添花：
 *    CiA402 里"使能"只打开功率级，**真正决定动作的是模式和设定值**。
 *    若 `0x6060 = 1`（定位）而 `0x607A` 非零，一使能它就自己走过去；
 *    若 `0x60FF` 非零，一使能轮子就转。
 *    ⇒ **没有确认这两项之前，绝不写 `0x6040`。**
 */
static const struct {
    uint8_t  op;      /**< `AMR_SDO_OP_UP` / `AMR_SDO_OP_DN` */
    uint8_t  node;
    uint16_t index;
    uint32_t value;   /**< 仅"写"用 */
} s_sdo_script[] = {
    /* ==================================================================
     * bring-up 脚本：**只做一件事 —— 让 node1 转一下**。
     *
     * ⚠️ 为什么砍到这么短（几轮实测换来的）：
     *    之前把"读映射 + 使能 + 运动"全塞进一条二十多步的脚本，结果是
     *    **任何一处出问题都会淹没其余全部** —— 实测出现过"第一笔写就
     *    `no-rsp`"，于是连"使能到底成没成"都看不出来。
     *    ⇒ **能确认的与会动作的，必须分开上板。**
     *      映射已经确知（`0x1602:1 = 0x60FF/32b`），不必每次再读一遍。
     *
     * ⚠️ 只针对**一台**：单轴、单变量，出问题时能一眼定位。
     *
     *    本轮驱动的是 **node2（右轮）**，用**正值**：已实测 `node1` = 左轮、
     *    负值 = 逆时针（与 §6.2"node1 前进为负"一致）；两台镜像安装，
     *    所以 node2 的"前进"符号应当相反。**这条镜像约定本身还没验过 —— 本轮就是去验它。**
     *
     *    ⚠️ 要换回 node1：把脚本里的节点号改回 `1`，并把速度符号取反；
     *       回读清单与 `[mot]` 行会跟着走（它们只认清单里的节点号）。
     * ================================================================== */

    /* ---- ① 取底数（含"根因参数"`0x6083` 的原值） ---- */
    { AMR_SDO_OP_UP, AMR_DEBUG_NODE, AMR_CAN_IDX_STATUSWORD, 0u },
    { AMR_SDO_OP_UP, AMR_DEBUG_NODE, AMR_CAN_IDX_MODE,       0u },
    { AMR_SDO_OP_UP, AMR_DEBUG_NODE, AMR_CAN_IDX_ACCEL,      0u },

#if AMR_BRINGUP_MOTION_TEST

    /* ---- ② 松轴：落到"准备好" ----
     * ⚠️ **必须在改模式之前**：CiA402 只在非使能状态收 `0x6060`。
     *    而驱动器不随 MCU 复位而复位 ⇒ 它此刻很可能还停在上次留下的状态里。 */
    { AMR_SDO_OP_DN, AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RELEASE },
    { AMR_SDO_OP_UP, AMR_DEBUG_NODE, AMR_CAN_IDX_STATUSWORD,  0u },

    /* ---- ③ 切速度模式 ----
     * 驱动器**存的默认模式是 `-4`（脉冲模式）**，那种模式下 `0x60FF` 被忽略、
     * 指令源是 `PUL`/`DIR` 引脚（本板上那两个脚已改作 LED）。 */
    { AMR_SDO_OP_DN, AMR_DEBUG_NODE, AMR_CAN_IDX_MODE, AMR_CAN_MODE_VELOCITY },
    { AMR_SDO_OP_UP, AMR_DEBUG_NODE, AMR_CAN_IDX_MODE, 0u },

    /* ---- ④ 写加减速：**`acc = 0` 就是"不动"的根因** ----
     *
     * 实测驱动器里 `0x6083` 存的是 **0**。模式 3 下驱动器要靠它把速度**爬**到
     * 设定值 ⇒ acc = 0 就永远爬不起来，而状态字照旧说"目标未达到"。
     * 值照抄手册附录 A.4（100 rps/s = 107,374），不自己定标度。
     *
     * ⚠️ 一般性认识：**"指令被接受"与"驱动器能动"是两件事**，
     *    中间还隔着"它有没有能力执行"的参数 —— 写完必须回读确认。 */
    { AMR_SDO_OP_DN, AMR_DEBUG_NODE, AMR_CAN_IDX_ACCEL, AMR_CAN_RAMP_RPS_X100 },
    { AMR_SDO_OP_UP, AMR_DEBUG_NODE, AMR_CAN_IDX_ACCEL, 0u },

    /* ---- ⑤ 逐级使能：`0x07 → 0x0F`，每级都回读 ----
     * CiA402 的状态迁移是**逐级**的："准备好(0x21)" 的合法输入是 `0x06`/`0x07`，
     * **没有直接到"运行使能"的那条边**。实测直接发 `0x0F` 只吃掉了"上电"那一半，
     * 状态字停在 `0x4233`（Switched on，bit2 没起来）。
     * 手册附录 A.1 只列了 `0x06`/`0x0F` 两个值（首尾），中间的 `0x07` 按标准补。 */
    { AMR_SDO_OP_DN, AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_SWITCH_ON },
    { AMR_SDO_OP_UP, AMR_DEBUG_NODE, AMR_CAN_IDX_STATUSWORD,  0u },

    /* ⚠️ **逐级之间必须留出时间。**
       两级只隔一拍（约 10 ms）时驱动器可能吃不下第二级 —— 实测：同一段序列
       node1 侥幸过了、node2 停在 `0x4231`（Ready）不动，而两笔写都回了"接受"。
       ⇒ 又一次是"**被接受 ≠ 生效**"，只是这次卡在时间上，不是参数上。 */
    { AMR_SDO_OP_WAIT, 0u, 0u, AMR_CAN_BRINGUP_STEP_GAP_MS },

    { AMR_SDO_OP_DN, AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_LOCK      },

    /* ⚠️ **等到真的进 `OP_EN` 再发运动指令**：`0x0F` 写成功 ≠ 立刻 `OP_EN`，
       不等就会拿旧状态去判，被 `not-OP_EN` 挡掉（实测：使能全 OK、运动全 BLOCK）。 */
    { AMR_SDO_OP_WAIT_ENABLED, AMR_DEBUG_NODE, 0u, AMR_CAN_BRINGUP_ENABLE_WAIT_MS },
    { AMR_SDO_OP_UP, AMR_DEBUG_NODE, AMR_CAN_IDX_STATUSWORD,  0u },

    /* ---- ⑥ 台架运动实验：**两台同时、同号（都正）**，重复 4 轮 ----
     *
     * 已实测：`node1` = **左轮**，**负值 = 逆时针**，与 §6.2"node1 前进为负"一致。
     * 两台镜像安装 ⇒ 推断 **node2 前进为正**。**本轮就是去验这条镜像约定**：
     * 若 node2 用正值转的方向与"前进"相符，约定成立；若反了，就得把它翻过来 ——
     * 那会直接影响后面里程计与差速的符号（错两次会变成"反馈恒与期望反号"这类难查的 bug）。
     *
     * ⚠️ 为什么是**多轮重复**而不是一次脉冲：
     *    起初做的是 3 秒 / 3 rpm（≈1/6 转），而且**在烧录后立刻转完** ——
     *    数据证明它转了，可现场根本没来得及看。
     *    ⇒ 每轮 20 秒 × 4 轮，**不必卡着时刻盯**；轮间 3 秒停顿顺带把
     *      "停得住"也演一遍。
     *
     * ⚠️ 设定值走 **RPDO3**：SDO 写 `0x60FF` 会被 PDO 接收缓冲覆盖
     *    （实测）。映射已确知：1 项、`0x60FF`、32 位。控制字带 bit4「新设定值」。
     * ⚠️ 仍然**有界**：4 轮之后脚本结束、速度归零。期间急停/防撞条一锁存，
     *    安全联动立刻把 `RPDO3` 置 0，后续几轮也会被写闸挡住（`mv=0`）。 */
    /* ⚠️ **第二台也发同号速度** —— "同号"是本实验的唯一自变量。 */
    { AMR_SDO_OP_RPDO3, 2u, AMR_CAN_IDX_TGT_VEL, AMR_CAN_BRINGUP_RPM_RAW },
    { AMR_SDO_OP_RPDO3, AMR_DEBUG_NODE, AMR_CAN_IDX_TGT_VEL, AMR_CAN_BRINGUP_RPM_RAW },
    { AMR_SDO_OP_DN,    AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_DN,    2u, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_WAIT,  0u, 0u,                      AMR_CAN_BRINGUP_HOLD_MS },
    { AMR_SDO_OP_RPDO3, AMR_DEBUG_NODE, AMR_CAN_IDX_TGT_VEL, 0u },
    { AMR_SDO_OP_RPDO3, 2u, AMR_CAN_IDX_TGT_VEL, 0u },
    { AMR_SDO_OP_DN,    AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_DN,    2u, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_WAIT,  0u, 0u,                      AMR_CAN_BRINGUP_GAP_MS },

    /* ⚠️ **第二台也发同号速度** —— "同号"是本实验的唯一自变量。 */
    { AMR_SDO_OP_RPDO3, 2u, AMR_CAN_IDX_TGT_VEL, AMR_CAN_BRINGUP_RPM_RAW },
    { AMR_SDO_OP_RPDO3, AMR_DEBUG_NODE, AMR_CAN_IDX_TGT_VEL, AMR_CAN_BRINGUP_RPM_RAW },
    { AMR_SDO_OP_DN,    AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_DN,    2u, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_WAIT,  0u, 0u,                      AMR_CAN_BRINGUP_HOLD_MS },
    { AMR_SDO_OP_RPDO3, AMR_DEBUG_NODE, AMR_CAN_IDX_TGT_VEL, 0u },
    { AMR_SDO_OP_RPDO3, 2u, AMR_CAN_IDX_TGT_VEL, 0u },
    { AMR_SDO_OP_DN,    AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_DN,    2u, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_WAIT,  0u, 0u,                      AMR_CAN_BRINGUP_GAP_MS },

    /* ⚠️ **第二台也发同号速度** —— "同号"是本实验的唯一自变量。 */
    { AMR_SDO_OP_RPDO3, 2u, AMR_CAN_IDX_TGT_VEL, AMR_CAN_BRINGUP_RPM_RAW },
    { AMR_SDO_OP_RPDO3, AMR_DEBUG_NODE, AMR_CAN_IDX_TGT_VEL, AMR_CAN_BRINGUP_RPM_RAW },
    { AMR_SDO_OP_DN,    AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_DN,    2u, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_WAIT,  0u, 0u,                      AMR_CAN_BRINGUP_HOLD_MS },
    { AMR_SDO_OP_RPDO3, AMR_DEBUG_NODE, AMR_CAN_IDX_TGT_VEL, 0u },
    { AMR_SDO_OP_RPDO3, 2u, AMR_CAN_IDX_TGT_VEL, 0u },
    { AMR_SDO_OP_DN,    AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_DN,    2u, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_WAIT,  0u, 0u,                      AMR_CAN_BRINGUP_GAP_MS },

    /* ⚠️ **第二台也发同号速度** —— "同号"是本实验的唯一自变量。 */
    { AMR_SDO_OP_RPDO3, 2u, AMR_CAN_IDX_TGT_VEL, AMR_CAN_BRINGUP_RPM_RAW },
    { AMR_SDO_OP_RPDO3, AMR_DEBUG_NODE, AMR_CAN_IDX_TGT_VEL, AMR_CAN_BRINGUP_RPM_RAW },
    { AMR_SDO_OP_DN,    AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_DN,    2u, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_WAIT,  0u, 0u,                      AMR_CAN_BRINGUP_HOLD_MS },
    { AMR_SDO_OP_RPDO3, AMR_DEBUG_NODE, AMR_CAN_IDX_TGT_VEL, 0u },
    { AMR_SDO_OP_RPDO3, 2u, AMR_CAN_IDX_TGT_VEL, 0u },
    { AMR_SDO_OP_DN,    AMR_DEBUG_NODE, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_DN,    2u, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RUN },
    { AMR_SDO_OP_WAIT,  0u, 0u,                      AMR_CAN_BRINGUP_GAP_MS },

    /* 收尾回读：**实际速度**与位置 —— "动了没有"的直接依据。 */
    { AMR_SDO_OP_UP, AMR_DEBUG_NODE, AMR_CAN_IDX_VEL_ACTUAL, 0u },
    { AMR_SDO_OP_UP, AMR_DEBUG_NODE, AMR_CAN_IDX_POS,        0u },

#else  /* !AMR_BRINGUP_MOTION_TEST —— **默认姿态：不动，而且必须是"显式"的不动** */

    /* ---- ②' 安全起步：**两台松轴 + 两台速度置零** ----
     *
     * ⚠️ 这两步**必须无条件做**，不能因为"这版不打算让电机动"就省掉。实测代价：
     *    把运动实验编译掉之后，**node2 仍以 9.6 rpm 一直转** ——
     *    因为**驱动器的速度设定值一直留在 RPDO3 的接收缓冲里**，直到有人改它。
     *
     * ⇒ **"不动"不是默认状态。** 这与"驱动器不随 MCU 复位而复位"是同一条：
     *    **它的状态比我们活得久**，所以每次上电都要把它按回安全值，
     *    而不是指望"我什么都没发，它就应该是停的"。 */
    { AMR_SDO_OP_DN,    1u, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RELEASE },
    { AMR_SDO_OP_DN,    2u, AMR_CAN_IDX_CONTROLWORD, AMR_CAN_CW_RELEASE },
    { AMR_SDO_OP_RPDO3, 1u, AMR_CAN_IDX_TGT_VEL,     0u },
    { AMR_SDO_OP_RPDO3, 2u, AMR_CAN_IDX_TGT_VEL,     0u },

#endif /* AMR_BRINGUP_MOTION_TEST */
};

#define AMR_SDO_SCRIPT_LEN  (sizeof(s_sdo_script) / sizeof(s_sdo_script[0]))

/**
 * 读/写的结果表：按 **(节点, 索引)** 存。
 *
 * ⚠️ 为什么读、写共用一个表而不是各存一份：
 *    `0x6040`（控制字）**只会被写、永远不被读**，`0x6060` 则**先读后写再读**。
 *    如果写的结果单独存一张表，加一个对象就得记得往两张表里都登记 ——
 *    迟早漏一张。共用表 + `used` 标记就只需要一处。
 *    `has_val`（读到过值）与 `acked`（写被接受）**必须分开**：
 *    写了 `0x6040` 之后只有 `acked` 会置起来，`has_val` 始终为 false ——
 *    这样 `sdo_val_get()` 不会把"写成功"冒名成"读到的值 0"。
 */
#define AMR_SDO_VAL_SLOTS   16u

static struct {
    uint8_t  node;
    uint16_t index;
    bool     used;      /**< 该槽已分配 */
    bool     has_val;   /**< 收到过上传（读）响应 ⇒ `raw`/`size` 有效 */
    uint32_t raw;       /**< 右对齐的原始字段，**未做符号扩展** */
    uint8_t  size;      /**< 1 / 2 / 4 字节，由响应说明符给出 */
    bool     acked;     /**< 收到过下载（写）确认 */
    uint32_t abort;     /**< 非 0 = 收到中止码（`0x80…` 响应） */
} s_sdo_val[AMR_SDO_VAL_SLOTS];

/** 已发出的步数（0 = 还没开始）。 */
static unsigned s_can_sdo_done;

/** `AMR_SDO_OP_WAIT` 那一步的起始 tick（0 = 本步还没开始计时）。 */
static TickType_t s_sdo_wait_started;

/**
 * 当前**被指令为非零速度**的节点（0 = 没有）。
 *
 * ⚠️ 这就是"发之后持续盯"要用的那个变量：写闸只在**写的那一刻**判定，
 *    设定值一旦发出去就不会自己归零。急停/防撞条在脉冲期间锁存时，
 *    必须有东西把已经发出去的设定值**撤回来**。
 */
static uint8_t s_sdo_vel_node;

/** 应急归零走到第几步（0 = 空闲）。三步见 `canopen_tick()` 里的联动段。 */
static uint8_t s_sdo_safe_zero_step;

/**
 * 写闸"**还不知道**"是指缺哪个对象（0 = 不缺，判据齐了）。
 *
 * ⚠️ 这个字段存在的目的是把两件事分开：
 *      `no-sw` / `no-tgt` / `no-mode` ⇒ **判据缺数据** ⇒ **重读、重试**
 *      `FAULT` / `not-OP_EN` / `tgt!=0` / … ⇒ **判据不成立** ⇒ 放弃并记录
 *    混为一谈的代价是实测过的：一次瞬时的读失败（n2 状态字没回来）让那一步
 *    被**永久**跳过，整条脚本白跑 —— 而它本来只要重读一次就好了。
 */
static uint16_t s_sdo_need_index;

/** 每一步"因为缺数据而重试"的次数上限。 */
#define AMR_SDO_RETRY_MAX   20u
static uint8_t s_sdo_retry[AMR_SDO_SCRIPT_LEN];

/** 每一步的结果，取值见 `AMR_SDO_RES_*`。 */
static uint8_t s_sdo_result[AMR_SDO_SCRIPT_LEN];

/**
 * 每一步写闸的**判定现场**（只用于打印）。
 *
 * ⚠️ 为什么要**按步**存：一个全局的"最近原因"会被后一步覆盖 —— 实测就吃了
 *    这个亏：日志只剩一句 `gate=ok`（那是**最后一笔**写的结果），前面几笔
 *    到底为什么被挡，全丢了。**诊断信息被覆盖 = 没有诊断。**
 *
 * 同时记下判定当时 node1 的三个值：原因字符串只说"是哪条判据不过"，
 * 而"当时看到的值是多少"才是下一步动作的依据。
 */
static struct {
    const char *reason;
    uint8_t     node;    /**< **让闸不过的那个节点**（0 = 全部通过） */
    uint32_t    sw;
    uint32_t    mode;
    uint32_t    tgt;
    bool        have;    /**< 是否真的判过（没有就不打印） */
} s_sdo_gate[AMR_SDO_SCRIPT_LEN];

/**
 * 最近一次让闸不过的节点号（0 = 都过）。
 *
 * ⚠️ **必须记"是哪个节点"，不能只记"值是多少"**：闸是**两台都判**，
 *    只记 node1 的值会得出矛盾结论 —— 实测出现过"记录里 node1 明明没问题
 *    却仍被挡"，因为挡它的其实是 node2。**诊断少一维，就等于没有诊断。**
 */
static uint8_t s_sdo_bad_node;

/** 最近一次写闸的判定原因（**只用于打印**，不参与任何判断）。 */
static const char *s_sdo_block = "-";

/**
 * 严格串行的 SDO：**上一步的响应回来了，才发下一步**。`-1` = 当前没在等。
 *
 * ⚠️ 这不是"讲究"，是实测出来的必要条件。之前的版本一步一拍往下冲、不等响应，
 *    于是写步拿到的是**过期的状态字**：闸看到 `sw=0x5637`（bit2 = OP_EN，
 *    那是**上电时**的状态），据此把"改模式"挡掉 —— 而实际上"松轴"早就
 *    把驱动器拉出 OP_EN 了。**判据拿的是旧值，闸就成了随机数。**
 *
 *    串行之后，"确认"与"动作"的先后由**流程**保证，不再依赖时序碰巧。
 *
 *    顺带也解决了"回读覆盖"的歧义：同一 (节点, 索引) 在一个脚本里出现多次时，
 *    只有**一个请求在飞**，响应必然属于它。
 */
/**
 * SDO 通道忙闲：**一个变量表达"有没有请求在飞"**。
 *
 * 用负数区分"脚本第几步"（≥ 0）与"非脚本的请求"：
 *   `AMR_SDO_AWAIT_NONE`  通道空闲 —— 脚本可以发下一步
 *   `AMR_SDO_AWAIT_POLL`  在等回读（`0x6041`）的响应
 * 让**回读也走同一条串行契约**，就不会出现"回读与脚本步同时在飞、
 * 响应归属说不清"的情况。
 */
#define AMR_SDO_AWAIT_NONE   (-1)
#define AMR_SDO_AWAIT_POLL   (-2)

static int s_can_sdo_await = AMR_SDO_AWAIT_NONE;

/* 写闸的判据**按对象分，而且必须结合当前状态** —— 见 `sdo_write_allowed()`。
   这里不再用"类别枚举"：试过，会在 `0x6040` 上翻车（同一个值方向相反）。 */

/** 等待响应的起点（配合下面的超时）。 */
static TickType_t s_sdo_await_since;

/**
 * 等响应最多多久。
 *
 * ⚠️ 要有超时，不能无限等：某个节点根本不回 SDO 时，脚本必须能走完并把
 *    "没回"这个结论打出来 —— 那本身就是诊断结果。卡住不动，等于把
 *    "节点掉线"变成"固件没反应"。
 */
#define AMR_SDO_RESP_TIMEOUT_MS  300u

/**
 * 常态回读的对象清单（轮询用）：**按顺序轮流问**，不固定问同一个。
 *
 * ⚠️ 为什么要有 node1 的"现场"量：轮子不动时，只读状态字分不出两种情形 ——
 *    **"驱动器在使劲但被机械卡住"** 和 **"驱动器根本没理这条指令"**。
 *    实际电流 `0x6078` 与**实际模式** `0x6061` 正好能把这两者分开：
 *      电流 ≈ 0   ⇒ 没在使劲（指令没生效 / 模式不对）
 *      电流 ≠ 0   ⇒ 在使劲（那就是机械或力矩上限的问题）
 *    `0x6061` 与 `0x6060` 的区别更关键：**前者才代表真的切过去了。**
 *
 * ⚠️ 清单里 `0x6061`/`0x606C` **附录 A.1 没有** —— 当探针用。不支持时驱动器会
 *    回中止帧，中止码会被记下来并打印（**"这个对象不存在"本身就是答案**）。
 */
static const struct {
    uint8_t  node;
    uint16_t index;
} s_sdo_poll[] = {
    /* ⚠️ **节点号跟着当前正在调试的那一台走** —— 回读属于它，不是固定的 node1。
       现在调 node2（右轮），所以这里是 2。 */
    /* ⚠️ **两台都轮询**：本轮是"两台同时同号"实验，必须同时看到两台的
       状态字与速度 —— 只盯一台的话，"另一台根本没动"会变成沉默的假象。 */
    { 1u, AMR_CAN_IDX_STATUSWORD  },
    { 1u, AMR_CAN_IDX_VEL_ACTUAL  },   /**< **判断"动了没有"的直接依据** */
    { 1u, AMR_CAN_IDX_POS         },
    { 2u, AMR_CAN_IDX_STATUSWORD  },
    { 2u, AMR_CAN_IDX_VEL_ACTUAL  },
    { 2u, AMR_CAN_IDX_POS         },
};

#define AMR_SDO_POLL_COUNT  (sizeof(s_sdo_poll) / sizeof(s_sdo_poll[0]))

/**
 * OD 探测清单：把**PDO 映射**读出来（一次性，只读）。
 *
 * 为什么非走这一步不可：驱动器**接受**了 `0x60FF = 52429`、也接受了
 * `0x6040 = 0x1F`（含 bit4 新设定值），却**纹丝不动**、电流也不变 ——
 * 唯一自洽的解释是**它的速度设定值不从 `0x60FF` 取，而从 RPDO3 取**。
 * 而 RPDO3 里装的是什么，本项目文档自己写着"自定义映射，无从查表"（§2）。
 * ⇒ **不能猜，直接问驱动器。** 读 `0x1602`（RPDO3 映射）就知道指令帧要什么。
 *
 * 读法（CiA402）：子索引 0 = **条目数**，子索引 n = 第 n 条映射，
 * 每条是 `(索引 << 16) | (子索引 << 8) | 位长`。
 *
 * ⚠️ 为什么单开一小块、不并进脚本：脚本与回读的**整条通路都假设子索引 = 0**，
 *    而这里读的正是 `0x1602:1` 这种带子索引的项。为十来个一次性诊断把全链路
 *    都加上子索引字段，改动面远大于收益。这一块**只读、只打印、不参与控制**，
 *    并且**跑在脚本之前**（脚本与回读都等它做完），所以它在飞时总线上只有它。
 */
static const struct {
    uint8_t  node;
    uint16_t index;
    uint8_t  sub;
    const char *label;
} s_od_probe[] = {
    /* ---- RPDO3（COB-ID 0x400+n）**映射**：指令帧里到底装什么 ---- */
    { 1u, 0x1602u, 0u, "rp3:n"   },
    { 1u, 0x1602u, 1u, "rp3:1"   },
    { 1u, 0x1602u, 2u, "rp3:2"   },
    { 1u, 0x1602u, 3u, "rp3:3"   },
    { 2u, 0x1602u, 0u, "rp3n2:n" },
    { 2u, 0x1602u, 1u, "rp3n2:1" },

    /* ---- RPDO3 的**通信参数**：COB-ID 与传输类型 ---- */
    { 1u, 0x1402u, 1u, "rc3:cob" },
    { 1u, 0x1402u, 2u, "rc3:tt"  },

    /* ---- TPDO2（COB-ID 0x280+n）映射：把反馈布局从"推断"变"确证" ---- */
    { 1u, 0x1A01u, 0u, "tp2:n"   },
    { 1u, 0x1A01u, 1u, "tp2:1"   },
    { 1u, 0x1A01u, 2u, "tp2:2"   },
    { 1u, 0x1801u, 1u, "tc2:cob" },
    { 1u, 0x1801u, 2u, "tc2:tt"  },

    /* ---- 限制类参数：**"有目标、没达到、不输出"就查这几个** ---- */
    { 1u, 0x6072u, 0u, "maxTq" },  /**< 最大力矩（若为 0 ⇒ 一点力都出不来） */
    { 1u, 0x6080u, 0u, "maxVel" }, /**< 最大速度限制 */
    { 1u, 0x6083u, 0u, "acc"   },  /**< 加减速：**模式 3 下若为 0，速度永远爬不起来** */
    { 1u, 0x6084u, 0u, "dec"   },
    { 1u, 0x6078u, 0u, "cur"   },  /**< 实际电流：**"在使劲"还是"没使劲"的分水岭** */
};

#define AMR_OD_PROBE_COUNT       (sizeof(s_od_probe) / sizeof(s_od_probe[0]))
#define AMR_OD_PROBE_SPLIT       13u    /**< 打印时在这里换行（PDO 映射 / 参数 两组） */
#define AMR_OD_PROBE_TIMEOUT_MS  200u   /**< 单项等响应上限 */
#define AMR_OD_PROBE_GAP_MS      10u    /**< 项间间隔，别背靠背 */

static unsigned   s_od_probe_next;

/**
 * 探测是否已完成。**初值 = true ⇒ 探测默认不跑**（诊断已用完，映射已确知）。
 *
 * ⚠️ 这是**显式关掉**，不是删掉：`0x1602`/`0x1A01` 那两条映射结论就是这么来的，
 *    将来加/换节点还会再用。想再读一次，把初值改回 `false` 即可 ——
 *    整套机制（清单、串行、精确匹配、打印）都还在。
 *
 * ⚠️ 为什么这一轮要关它：把"读映射"和"让它转"塞在同一次上板里，**任何一处
 *    出问题都会淹没另一处**。实测就是这样 —— 长脚本第一笔写就 `no-rsp`，
 *    于是连"使能到底成没成"都看不出来。**能确认的与会动作的，必须分开上板。**
 */
static bool       s_od_probe_done = true;
static TickType_t s_od_probe_last;

/**
 * 正在等响应的探测项（`-1` = 没有）。
 *
 * ⚠️ **必须记下来并按它对响应做精确匹配** —— 这是被实测打脸之后加的：
 *    原以为"探测期间只有一个请求在飞，响应必然是它的"，可**超时**会打破它 ——
 *    某项超时后脚本往前走，**迟到的响应就落在下一项上**，从此整张表错位一格
 *    （实测就是 `rp3:n=--`，后面全部前移）。
 *    ⇒ **"只有一个在飞"这个前提一旦会被超时破坏，响应匹配就必须回到显式比对。**
 */
static int s_od_probe_await = -1;

static struct {
    bool     got;
    uint32_t raw;
    uint8_t  size;
    uint32_t abort;
} s_od_probe_val[AMR_OD_PROBE_COUNT];

static unsigned s_sdo_poll_next;   /**< 下一项问清单里的第几条 */

/**
 * 脚本走完之后**周期性回读**的间隔。
 *
 * ⚠️ 为什么需要（实测）：使能类的状态迁移**不是瞬时的**。上一轮 `0x0F` 发出去、
 *    驱动器也回了"写成功"，但回读到的状态字还是 `0x4233`（Switched on）；
 *    它是**在那之后**才进到 `Operation enabled` 的 —— 下一次上电读到的
 *    `0x5637`（bit2=1）就是证据。只回读一次，必然拍在迁移**之前**，
 *    于是"到底使能没有"永远看不到。
 *    ⇒ **要观察一个会变的量，就不能只读一次。**
 */
#define AMR_SDO_POLL_PERIOD_MS   250u

static TickType_t s_sdo_poll_last;

/* ------------------------------------------------------------------ */
/* 时刻换算                                                            */
/*                                                                     */
/* 与 supervisor.c 同一约定：DWT 的 CYCCNT 只用于运行时间统计，          */
/* 看门狗与任务上报用内核 tick 换算即可（时限本就是毫秒量级）。          */
/* ------------------------------------------------------------------ */

static amr_time_us_t now_us(void)
{
    return (amr_time_us_t)((uint32_t)xTaskGetTickCount() * 1000u);
}

/* ------------------------------------------------------------------ */
/* CAN 总线的一拍                                                      */
/*                                                                     */
/* **台架验证用**：只做出队与计数，**不发任何报文、不解析**。           */
/* 目的很单一 —— 趁车架起来的时候一次性验掉物理层：接线、终端电阻、     */
/* 波特率、节点 ID。收到 Heartbeat 就说明这四样全对。                  */
/*                                                                     */
/* ⚠️ 这里**刻意不发帧**：一上来就发 PDO 等于在 NMT 状态未知、无人看护  */
/*    的情况下驱动电机，而本任务还没有能力管那个状态。                  */
/*    发送留给 `canopen_stack`（见下面的 `TODO(canopen)`）。            */
/* ------------------------------------------------------------------ */

/** 本车已知 COB-ID（依据 docs/can-protocol.md §2，均为实测反推）。 */
#define AMR_CAN_HB_BASE     0x700u   /**< +node ⇒ 0x701~0x704，约 1 Hz */
#define AMR_CAN_HB_NODE_MIN 1u
#define AMR_CAN_HB_NODE_MAX 4u
#define AMR_CAN_SYNC_ID     0x080u   /**< DLC 0，约 99 Hz */
#define AMR_CAN_EMCY_BASE   0x080u   /**< +node ⇒ 0x081~0x084（SYNC 也在这个基址，靠 DLC 区分） */
#define AMR_CAN_EMCY_MAX    0x0FFu
#define AMR_CAN_HB_ID_MAX   0x77Fu   /**< 0x70x 那一段的上界（心跳 / boot-up / NMT Error Control） */

/** NMT Module Control —— 标准里它的 COB-ID 就是 0x000。 */
#define AMR_CAN_NMT_ID      0x000u

/**
 * 上电后延迟多久发 NMT Start。
 *
 * 3 秒是"让驱动器先把自己启动流程走完"的经验值：驱动器上电后要先发 boot-up、
 * 再进 Pre-operational，过早打扰没有意义。也顺带避开了网络/日志的启动期。
 */
#define AMR_CAN_NMT_DELAY_MS  3000u

/** NMT 控制字：01 = Start Remote Node；第 2 字节的 node-id 取 0 = **所有节点**。 */
#define AMR_CAN_NMT_CMD_START  0x01u

/**
 * SYNC 周期（ms）—— **同步 PDO 的节拍**。
 *
 * 依据 `docs/can-protocol.md` §1：原厂 SYNC 实测 **99 Hz**（周期 10.1 ms），
 * 而 §5 里各节点的 PDO 上报率**也正好是 99 Hz** ⇒ **那些 PDO 是同步的**。
 *
 * ⇒ 没有 SYNC，驱动器即使进了 Operational，同步 TPDO 也永远不发 ——
 *    这正是"发完 NMT Start 总线仍然死寂"的原因。
 *
 * 取 10 ms（100 Hz）与原厂的 99 Hz 等价（原厂是 10.1 ms）。
 */
#define AMR_CAN_SYNC_PERIOD_MS  10u

/* ------------------------------------------------------------------
 * ⚠️⚠️ 正式电机栈与台架探针**在 SDO 通道上互斥** —— 这个开关同时切换两边
 *
 * 为什么必须绑在一起：本文件里的 OD 探测、SDO 脚本、回读轮询都直接用裸帧占用
 * **同一个 SDO 通道**（每台驱动器在任一时刻只能有一个在途请求）。若让正式的
 * `motor_device` 使能序列与它们并存，两边的请求会互相抢响应：表现为
 * "两边都报超时"，而现场看到的是同一句话 —— **轮子不动**。
 *
 * 而且这两者本来就该交接：探针的任务是**把不知道的测出来**，测完就该让位。
 *
 *   = 0（当前）：探针模式。只做 OD 探测 / SDO 脚本 / 回读轮询，**不发运动指令**。
 *                正式栈只被动收帧（帧层路由与 TPDO2/心跳解析照常跑，可供诊断）。
 *   = 1        ：正式模式。探针全部让位；NMT 之后由 `motor_device` 走完整使能序列，
 *                运动环开始按命令快照下发 RPDO3。
 *
 * ⚠️ 改成 1 之前请确认：**车轮悬空**、且清楚"上电后驱动器会真的被使能"。
 * ------------------------------------------------------------------ */
#define AMR_MOTOR_AUTO_START    1

/**
 * 机构方向台架（**默认关**）。非 0 ⇒ 打开。
 *
 * ## 它要回答什么
 *   `mechanism_control` 的参数里有一项**没有实测过**：**方向极性**
 *   （"速度为正 = 顺时针"）。而 `arm_mrad_per_rev` 同样没有实测 ⇒
 *   **没法用物理量表达一个"已知安全"的命令**（换算是拿占位值算出来的 ✗）。
 *   ⇒ 本台架把这两件事一次测掉：
 *     ① 给托盘一个**小的正速度**，看它**往哪边转** ⇒ 极性 ✓
 *     ② 同时读 `[mech]` 的 `pos` 增量 ⇒ 标度的第一个数据点 ✓
 *
 * ## ⚠️ 保护只有人和急停
 *   **旋转限位（IN03）没有进安全表决**（一路 DI 分不出 CW/CCW，见
 *   `drivers/safety/safety_channel.c`）⇒ 这次运动**没有任何软件限位**。
 *   ⇒ 量取到"看得见"为止：**15 mrad/s × 1 秒**，按占位标度换算成驱动器单位
 *     ≈ `16,148`（≈ **0.90 rpm 驱动轴 ≈ 5.4°/秒**）—— **注意这只是驱动轴转了多少**，
 *     托盘实际转多少取决于那个同样没实测的减速比，**说不出来**。
 *   ⇒ 机构**不能手推**时更是如此：起点未知，只能靠小量 + 人看着。
 *
 * ## 执行时序（上电后）
 *   使能序列跑完（托盘进 `st=2`）⇒ **再等 5 秒**（给人就位的时间）⇒ **动 1 秒** ⇒ 自动停。
 *
 * ⚠️ 测完把本值改回 0。
 */
#define AMR_MECH_BENCH_MRAD_S   0

/** 托盘就绪后**再等**这么久才动（ms）：给人就位、手放到急停上的时间。 */
#define AMR_MECH_BENCH_DELAY_MS 5000u

/** 运动持续时长（ms）。动完**自动归零**，不依赖任何人操作。 */
#define AMR_MECH_BENCH_MS       1000u

/**
 * 托盘旋转**位移标定**台架：转到"我们以为的 N 度"就停（0 = 关）。
 *
 * ## 为什么这样测（比"定时跑一段"好）
 *   程序用**编码器积分**自己判断到没到目标 ⇒ 动作**有界**、停止点**精确**，
 *   而人只需要在托盘上做一处标记、读**实际转了多少度**：
 *
 *       真值 = 占位值 × (实际角度 / N 度)
 *
 *   ⇒ **不需要知道速度**，也不需要跑很久就为"多转一点"（精度全在读数上）。
 *
 * ## 两道兜底（2026-10-09 那次"停不下来"的教训）
 *   台架一旦会动，"停止"就必须**不只依赖一条路径**：
 *   ① 到目标的正常停（发 0）
 *   ② **总时长上限** `AMR_MECH_BENCH_CAP_MS`
 *   ③ **增量上限**：|Δpos| 超过目标 2 倍即停（防占位标度错到离谱时一路转下去）
 *   任一触到 ⇒ `amr_motor_all_stop()` **硬停**。
 */
#define AMR_MECH_BENCH_DEG      0

/**
 * 占位标度：每**驱动轴**转对应托盘多少 mrad。**本台架要测的就是它。**
 * 先按 1000（≈57°/驱动轴转）折算目标；实测后按上面的公式回填真值。
 */
#define AMR_MECH_BENCH_PLACEHOLDER_MRAD_PER_REV  219

/**
 * 定角台架的运动速度（mrad/s）。
 *
 * ⚠️ 2026-10-09 由 15 提到 **150（10 倍）**：15 时到 90° 要 **105 秒**，现场等太久 ✗。
 *    150 换算成驱动器单位 ≈ 161,478（**约 9 rpm 驱动轴**）⇒ 90° 约 **10.5 秒** ✓。
 *    驱动器自身的加减速斜坡是 100 rps/s ⇒ 0 → 9 rpm 只要约 **0.25 s** ✓，
 *    对托盘这类负载是温和的 ✓。
 */
#define AMR_MECH_BENCH_DEG_SPEED_MRAD_S  700

/**
 * 定角台架的**总时长硬上限**（ms）。
 *
 * ⚠️ 它兜的是**真实角度**的上界 ⇒ **必须跟着速度走**：提到 150 mrad/s 后
 *    正常到目标只要约 10.5 s ⇒ 取 60 s（≈5.7 倍余量）⇒ 最坏约 510°（1.4 圈）。
 *    另有增量上限一道（2 倍目标 ⇒ 约 180°）⇒ **两者取先到者** ✓。
 */
#define AMR_MECH_BENCH_CAP_MS            900000u

/**
 * 台架专用：上电后**自动清一次急停锁存**（0 = 关，正常构建必须是 0）。
 *
 * ⚠️⚠️ **真机上绝不允许这么做。** 锁存的意义正是"发生了危险事件，必须有人确认
 *    现场之后**显式**复位"（见 `safety_supervisor.h` 的表格）。正式路径是主控
 *    下发 `CMD_RESET_FAULT`（L6，尚未实现）。
 *
 * 台架需要它，是因为 L6 还不存在 ⇒ 不放开就只能靠改代码来解锁。
 *
 * 代码里的两道约束（不是为了好看，缺一条它就变成"把锁存废掉"✗）：
 *   ① 只在**启动约 3 秒后**才动手 —— 安全表决（1 ms 任务）必须先跑过第一拍，
 *      否则清的是一张还没填过的空表，看不出任何效果；
 *   ② 只在**急停信号确实已解除**时才清（`!amr_safety_src_active(ESTOP)`）——
 *      还按着就清，等于让锁存形同虚设。
 * 清一次即止。
 */
#define AMR_BENCH_CLEAR_ESTOP    0

/**
 * TPDO2 —— 驱动器**反馈帧**的 COB-ID 段与格式。
 *
 * 依据 `docs/can-protocol.md` §2 与 §4（8 份抓包、跨 3 种电机，结论一致）：
 *
 *     COB-ID = 0x280 + node     （0x281~0x284，DLC 8）
 *     ⚠️ 下面的 BASE 取的是 **0x281**（node1 的 ID），不是 0x280 ——
 *        下标要用 `id - BASE` 得到 0..3。取 0x280 会让 node4 落到下标 4、
 *        越界被丢，同时把 node3 的帧错认成 node4（2026-10-08 踩过）。
 *     b0..b3 = 实际位置 `0x6063`，int32 小端，单位 inc
 *     b4..b7 = 实际速度，        int32 小端，与速度指令同量纲
 *
 * ⚠️ 本帧**不含状态字**（§4.1）：拿不到使能/故障/限位任何状态位。
 *    故障只能另找通道（SDO 读 `0x6041` 或心跳超时）。
 *
 * ⚠️ node1/2（行走）**静止时完全沉默**（§5），所以这一行里长期看不到 1/2
 *    是正常的，不是丢帧。
 */
#define AMR_CAN_TPD2_BASE    0x281u
#define AMR_CAN_TPD2_MAX     0x284u
#define AMR_CAN_TPD2_NODES   4u

/**
 * RPDO3（**真正的速度指令通道**）：`0x400 + node` ⇒ `0x401`~`0x404`（§2.1）。
 *
 * ⚠️ 为什么最终还得走它 —— 这一条是本项目最贵的一课：
 *    SDO 写 `0x60FF = 52429` **被驱动器接受**（回 `0x60` 确认），
 *    可**回读时它已经变成 0**（脉冲期间 `tgt=0`，实测）。
 *    ⇒ 驱动器的速度设定值**从 RPDO3 的接收缓冲里刷**，缓冲区空着就是 0，
 *      SDO 写进去的值随即被覆盖。
 *
 * ⚠️ 映射已读出，不用猜（`0x1602:1 = 0x60FF / 子索引 0 / 32 位`）⇒
 *    **载荷 = 4 字节小端的目标速度**，DLC = 4。
 */
#define AMR_CAN_RPDO3_BASE   0x400u

/* 编译期核对：`s_can_tpd2` 的长度（上面的字面量 4）必须等于这个宏。
   放在这里而不是声明处，是因为宏定义在本文件里位于静态区之后。 */
_Static_assert(sizeof(s_can_tpd2) / sizeof(s_can_tpd2[0]) == AMR_CAN_TPD2_NODES,
               "s_can_tpd2 的长度与 AMR_CAN_TPD2_NODES 不一致");

/**
 * SDO —— 读/写驱动器的对象字典。
 *
 * COB-ID（can-protocol.md §2.1，预定义连接集）：
 *     客户端 → 服务器（请求） 0x600 + node ⇒ 0x601~0x604
 *     服务器 → 客户端（响应） 0x580 + node ⇒ 0x581~0x584
 *
 * 命令说明符：
 *     0x40            **上传（读）请求**
 *     0x4F/0x4B/0x43  上传响应，数据 1/2/4 字节
 *     0x2F/0x2B/0x23  **加速下载（写）请求**，数据 1/2/4 字节
 *     0x60            下载响应（写被接受）
 *     0x80            中止响应，其后 4 字节是中止码
 *
 * ⚠️ **"写"从 `s_sdo_script` 里那几步才出现**，而且是 bring-up 阶段唯一
 *    会动的东西 —— 所以每一步写都先过 `sdo_write_allowed()` 那道闸。
 *    在此之前本文件**只读过**：SDO 通路必须先验通，使能序列必须走它。
 */
#define AMR_CAN_SDO_REQ_BASE    0x600u
#define AMR_CAN_SDO_RSP_BASE    0x580u
#define AMR_CAN_SDO_UPLOAD_REQ  0x40u
#define AMR_CAN_SDO_UPLOAD_RSP1 0x4Fu
#define AMR_CAN_SDO_UPLOAD_RSP2 0x4Bu
#define AMR_CAN_SDO_UPLOAD_RSP4 0x43u

/** 加速下载请求：说明符的低 2 位编码"数据占几字节"（`n = 4 - size` 左移 2 位）。 */
#define AMR_CAN_SDO_DL_SIZE1    0x2Fu
#define AMR_CAN_SDO_DL_SIZE2    0x2Bu
#define AMR_CAN_SDO_DL_SIZE4    0x23u

#define AMR_CAN_SDO_DOWNLOAD_RSP 0x60u   /**< 下载响应：写被接受 */
#define AMR_CAN_SDO_ABORT_RSP    0x80u   /**< 中止响应：**写被拒的现场证据** */

/* ------------------------------------------------------------------
 * ⚠️ 对象字典相关的宏（`AMR_CAN_IDX_*` / `AMR_CAN_CW_*` / `AMR_CAN_MODE_*` /
 *    `AMR_CAN_SW_*`）**定义在静态区之上**，不在这里。
 *
 *    原因：脚本 `s_sdo_script` 是文件作用域数组，要用它们。本文件把其它
 *    CAN 常量放在这里（离使用处近），结果"静态区引用下面的宏"已经踩了
 *    **三次**（`AMR_CAN_TPD2_NODES`、`AMR_CAN_IDX_*`，以及把新宏又加到
 *    这里的那一次），报错都是 `'XXX' undeclared here (not in a function)`。
 *    规则：**静态区要用到的常量，就定义在静态区之上。**
 * ------------------------------------------------------------------ */

/** NMT 之后再过多久发 SDO 请求，留出驱动器进 Operational 的时间。 */
#define AMR_CAN_SDO_DELAY_MS    200u

/** 位置：`2^16 = 65536` inc 每转（§6.1，与手册 65536 一致）。 */
#define AMR_CAN_INC_PER_REV  65536

/**
 * 速度字段：17942单位/rpm，与已实测更正的底盘配置一致。
 * 原17476来自“两者都是2的幂”的旧假设，已被§6.1台架记录否定。
 * 本常量只用于诊断显示；既有实验的固定raw命令不因显示修正而改变。
 */
#define AMR_CAN_SPD_PER_RPM  17942

/** 单拍最多出队的帧数，防止异常情况下把本拍拖长。 */
#define AMR_CAN_DRAIN_MAX   64u

/**
 * @brief inc → **毫转**（mrev）。65536 inc = 1 转（can-protocol.md §6.1）。
 *
 * 为什么不用浮点：本工程接口上禁用 float，而且 printf 的浮点支持不一定编进来。
 * 用"毫单位"整数表示足够诊断，且**不会引入任何标度误差**。
 *
 * ⚠️ 除法分两步是为了避免 int32 溢出：位置实测可达 2^29，直接乘 1000 就炸了。
 */
static int32_t inc_to_mrev(int32_t inc)
{
    return ((inc / AMR_CAN_INC_PER_REV) * 1000)
         + (((inc % AMR_CAN_INC_PER_REV) * 1000) / AMR_CAN_INC_PER_REV);
}

/** @brief 速度字段 → **毫 rpm**。理由与溢出处理同上。 */
static int32_t raw_to_mrpm(int32_t raw)
{
    return ((raw / AMR_CAN_SPD_PER_RPM) * 1000)
         + (((raw % AMR_CAN_SPD_PER_RPM) * 1000) / AMR_CAN_SPD_PER_RPM);
}

/** @brief 把"毫单位"的值打成 `x.yyy`（带符号），省得每处都写格式化细节。 */
static void print_milli(int32_t v, const char *unit)
{
    const long a = (v < 0) ? -(long)v : (long)v;

    printf("%s%ld.%03ld%s", (v < 0) ? "-" : "", a / 1000L, a % 1000L, unit);
}

/**
 * @brief 把 SDO 原始字段按它的**字节数**做符号扩展。
 *
 * ⚠️ 不能一律当无符号看：`0x6060` 是 **I8**，而 `-3`（立即速度模式）是
 *    **合法取值** —— 按 U8 读会显示成 253，而 253 看着也"像个模式号"，
 *    很容易就在使能前被误判放过。`0x60FF` 是 I32，同理。
 */
static long sdo_signed(uint32_t raw, uint8_t size)
{
    if (size == 1u) {
        return (long)(int8_t)(uint8_t)raw;
    }
    if (size == 2u) {
        return (long)(int16_t)(uint16_t)raw;
    }

    return (long)(int32_t)raw;
}

/* ------------------------------------------------------------------ */
/* SDO 结果表                                                          */
/* ------------------------------------------------------------------ */

/** @brief 找已分配的槽；没有则返回 -1。 */
static int sdo_slot_get(uint8_t node, uint16_t index)
{
    unsigned i;

    for (i = 0u; i < AMR_SDO_VAL_SLOTS; i++) {
        if (s_sdo_val[i].used && (s_sdo_val[i].node == node) &&
            (s_sdo_val[i].index == index)) {
            return (int)i;
        }
    }

    return -1;
}

/** @brief 找槽，没有就分配一个；分配不下则返回 -1（宁可丢显示，也不越界）。 */
static int sdo_slot_touch(uint8_t node, uint16_t index)
{
    const int slot = sdo_slot_get(node, index);
    unsigned  i;

    if (slot >= 0) {
        return slot;
    }

    for (i = 0u; i < AMR_SDO_VAL_SLOTS; i++) {
        if (!s_sdo_val[i].used) {
            s_sdo_val[i].node  = node;
            s_sdo_val[i].index = index;
            s_sdo_val[i].used  = true;
            return (int)i;
        }
    }

    return -1;
}

/**
 * @brief 取"读到过"的值。
 *
 * ⚠️ 只认 `has_val` —— 被写过的对象（如 `0x6040`）虽然占了槽，
 *    但**从没读到过值**，这里必须返回 false，否则会把"写成功"当成"读到了 0"。
 */
static bool sdo_val_get(uint8_t node, uint16_t index, uint32_t *raw, uint8_t *size)
{
    const int slot = sdo_slot_get(node, index);

    if ((slot < 0) || !s_sdo_val[slot].has_val) {
        return false;
    }

    if (raw != NULL) {
        *raw = s_sdo_val[slot].raw;
    }
    if (size != NULL) {
        *size = s_sdo_val[slot].size;
    }

    return true;
}

/**
 * @brief 某个索引"写"的时候数据占几字节 —— 由对象字典里的类型定死。
 *
 * 写错字节数会被驱动器用"中止"顶回来，所以这张表必须与附录 A.1 对齐：
 *   `0x6040` U16 → 2 字节、`0x6060` I8 → 1 字节。
 */
static uint8_t sdo_write_size(uint16_t index)
{
    if (index == AMR_CAN_IDX_MODE) {
        return 1u;
    }
    if (index == AMR_CAN_IDX_CONTROLWORD) {
        return 2u;
    }

    return 4u;
}

/**
 * @brief 这个工作模式算不算"速度模式"。
 *
 * ⚠️ **两个都要算**：`3`（速度，走驱动器自己的斜坡 `0x6083/84`）与
 *    `-3`（立即速度）。判据只认一个的话，换模式时判据必须同步改
 *    —— 而"两处要一起改"迟早会漏一处（本项目已经栽过）。
 */
static bool sdo_mode_is_velocity(int32_t mode)
{
    return (mode == (int32_t)AMR_CAN_MODE_VELOCITY) ||
           (mode == (int32_t)AMR_CAN_MODE_VEL_IMMED);
}

/** @brief 记下某一步写闸的判定现场（**只用于打印**，放在判完、发之前）。 */
static void sdo_gate_snapshot(unsigned step)
{
    s_sdo_gate[step].reason = s_sdo_block;
    s_sdo_gate[step].node   = (s_sdo_bad_node != 0u) ? s_sdo_bad_node : 1u;
    s_sdo_gate[step].have   = true;

    (void)sdo_val_get(s_sdo_gate[step].node, AMR_CAN_IDX_STATUSWORD,
                      &s_sdo_gate[step].sw, NULL);
    (void)sdo_val_get(s_sdo_gate[step].node, AMR_CAN_IDX_MODE,
                      &s_sdo_gate[step].mode, NULL);
    (void)sdo_val_get(s_sdo_gate[step].node, AMR_CAN_IDX_TGT_VEL,
                      &s_sdo_gate[step].tgt, NULL);
}

/**
 * @brief 指定节点是否已在"运行使能"（`OP_EN`，bit2）。
 *
 * ⚠️ 只看**一个节点** —— 与写闸同一个取舍（见 `sdo_write_allowed`）：
 *    等待步等的是"我要动的那一台"，不是"全部轴"。
 *
 * ⚠️ 这个函数存在的唯一理由是：**"确认"必须等到成立，而不是读过一次就算**。
 *    实测两次栽在同一处 —— `0x0F` 写成功之后，状态字**不是立刻**变成
 *    `OP_EN`，而脚本不等就往下走，运动指令的闸看到旧状态、必然被判
 *    `not-OP_EN` 挡掉（一次实测：使能全 OK、运动全 BLOCK）。
 */
static bool sdo_node_op_enabled(uint8_t node)
{
    uint32_t sw = 0u;

    return sdo_val_get(node, AMR_CAN_IDX_STATUSWORD, &sw, NULL) &&
           ((sw & AMR_CAN_SW_OP_ENABLED) != 0u);
}

/**
 * @brief 各节点的指令幅值上限（`can-protocol.md` §2.1 表，**实测的原厂上限**）。
 *
 * ⚠️ 这是**最后一道拦**，不是给操作者参考的数字：上限写错一位（多/少个 0）
 *    的指令本该被驱动器拒收，但"驱动器会拒收"是它的行为、不是我们的保证。
 *    闸里自己再挡一次，就不指望驱动器替我们兜底。
 *
 * ⚠️ §2.1 的表本次抄到 node3 就断了，**node4 那一格没看到**，这里按 node3
 *    的值取（偏保守）。真要用 node4 之前，先把那一格补上。
 */
static uint32_t sdo_vel_limit(uint8_t node)
{
    return (node <= 2u) ? 717088u : 6301100u;
}

/**
 * @brief 写闸：**任何 SDO 写入之前都必须过这里**。
 *
 * 判据为什么必须在**发之前**成立：`0x6040` 一发出去就生效，**没法撤回**。
 * "先写下去、再回读检查"是错的做法 —— 检查的时候动作已经发生了。
 *
 * ⚠️ **判据按"写哪个对象"分，而且必须把"当前状态"一起放进来。**
 *    这不是洁癖，是实测逼出来的：同一个控制字 `0x0F`，在**未使能**时是
 *    "开门"（出力级上电、轴上加力），在**已使能**时只是"不要再要新设定值"
 *    （关门）—— **同一条报文，方向相反**。
 *    ⇒ 只按"值"分类永远会有反例。**方向取决于状态，就必须把状态写进判据。**
 *
 * 逐条规则：
 *
 * | 写什么 | 前提 |
 * | --- | --- |
 * | `0x6040 = 0x06`（松轴）、`0x60FF = 0`（速度归零） | **无条件放行**：安全关门方向不能有闸 |
 * | 其余全部 | 安全脊柱放行 + 两台无故障 + 两台都读到过 |
 * | `0x6060`（改模式） | **未使能**（CiA402 要求）+ `0x60FF = 0` |
 * | `0x6040`，**未使能**时 | 只可能是"使能"：模式已确认是速度 + `0x60FF = 0` + 不许同时要"新设定值" |
 * | `0x6040`，**已使能**时 | 运行态调整：模式已确认是速度（其余随它） |
 * | `0x60FF ≠ 0` | **已使能** + 模式已确认是速度 + **幅值在限内** |
 *
 * ⚠️ 这是**软件闸**，不是安全功能本身。真正的安全由急停硬切动力和
 *    安全脊柱的锁存负责；这里只是不让"明显不该写的东西"上总线。
 */
static bool sdo_write_allowed(uint8_t which_node, uint16_t index, uint32_t value)
{
    unsigned node;

    /* ---------- 无条件的"关门"写 ---------- */
    if ((index == AMR_CAN_IDX_CONTROLWORD) && (value == AMR_CAN_CW_RELEASE)) {
        s_sdo_bad_node = 0u;
        s_sdo_block = "release";
        return true;
    }
    if ((index == AMR_CAN_IDX_TGT_VEL) && (value == 0u)) {
        s_sdo_bad_node = 0u;
        s_sdo_block = "vel-zero";
        return true;
    }

    s_sdo_need_index = 0u;                  /* 判据齐了就清掉"缺数据"标记 */

    if (!amr_safety_motion_enabled()) {
        s_sdo_block = "safety";
        return false;
    }

    /* ⚠️ **只判"要动的那一台"**（`which_node`）。
       先前判两台，本意是"两台都准备好才动手"；实测代价是 —— **另一台任何一次
       读失败（`no-sw`）都会把要动的那一台一起挡住**：把耦合当严谨，结果是被
       无关的一端拖死，而且现场看不出来"到底是谁的问题"。
       ⚠️ 这是**台架单轴调试**的取舍。将来要恢复"多轴联动前的整体校验"，它应该
          是一条**显式策略**（起运动前统一校验全部轴），而不是散落在每一笔写的判据里。 */
    for (node = (unsigned)which_node; node <= (unsigned)which_node; node++) {
        uint32_t sw   = 0u;
        uint32_t mode = 0u;
        uint32_t tgt  = 0u;
        bool     op_en;
        bool     want_run;

        if (!sdo_val_get((uint8_t)node, AMR_CAN_IDX_STATUSWORD, &sw, NULL)) {
            s_sdo_block      = "no-sw";
            s_sdo_bad_node   = (uint8_t)node;
            s_sdo_need_index = AMR_CAN_IDX_STATUSWORD;   /* **缺数据** ⇒ 重读 */
            return false;
        }
        if ((sw & AMR_CAN_SW_FAULT) != 0u) {
            s_sdo_block = "FAULT";
            s_sdo_bad_node = (uint8_t)node;
            return false;
        }
        if (!sdo_val_get((uint8_t)node, AMR_CAN_IDX_TGT_VEL, &tgt, NULL)) {
            s_sdo_block      = "no-tgt";
            s_sdo_bad_node   = (uint8_t)node;
            s_sdo_need_index = AMR_CAN_IDX_TGT_VEL;
            return false;
        }

        /* `0x6083`/`0x6084`（加减速）是**配置类**：与"转不转"无关，
           只要求安全 + 无故障 + 设定值为 0 时改。**不要求使能状态**
           （配置本来就该在使能之前做好），也不要求模式已生效。 */
        if ((index == AMR_CAN_IDX_ACCEL) || (index == AMR_CAN_IDX_DECEL)) {
            if ((int32_t)tgt != 0) {
                s_sdo_block = "tgt!=0";
                s_sdo_bad_node = (uint8_t)node;
                return false;
            }
            continue;                       /* 这一台通过，看下一台 */
        }

        /* ⚠️ "已使能"看 **bit2（运行使能）**，不能看 bit1 —— bit1 是 CiA402 的
         *    "Switched on"（**中间态**），逐级使能时它必然先起来；拿它当
         *    "已使能"，后面 `0x0F` 那一级就永远发不出去。
         *
         *    另注：驱动器**不会因为 MCU 复位而复位**。这条实测触发过 ——
         *    上一轮成功的 `0x0F` 让驱动器停在 OP_EN，MCU 重新上电后第一次
         *    读到的就是 `0x5637`(bit2=1)。**所以脚本必须先松轴，再改模式。** */
        op_en    = ((sw & AMR_CAN_SW_OP_ENABLED) != 0u);
        want_run = ((value & AMR_CAN_CW_NEWSP) != 0u);

        /* 模式检查：**改模式本身不要求** —— 那时模式还没改过来，要求它就等于
         * "永远改不了模式"。这是个自锁判据，写在这里免得将来被"统一"掉。 */
        if (index != AMR_CAN_IDX_MODE) {
            if (!sdo_val_get((uint8_t)node, AMR_CAN_IDX_MODE, &mode, NULL)) {
                s_sdo_block      = "no-mode";
                s_sdo_bad_node   = (uint8_t)node;
                s_sdo_need_index = AMR_CAN_IDX_MODE;
                return false;
            }
            if (!sdo_mode_is_velocity((int32_t)mode)) {
                s_sdo_block = "mode!=vel";
                s_sdo_bad_node = (uint8_t)node;
                return false;
            }
        }

        if (index == AMR_CAN_IDX_MODE) {
            /* 改模式：只能**未使能**时做（CiA402 要求） */
            if (op_en) {
                s_sdo_block = "already-OP_EN";
                s_sdo_bad_node = (uint8_t)node;
                return false;
            }
            if ((int32_t)tgt != 0) {
                s_sdo_block = "tgt!=0";
                s_sdo_bad_node = (uint8_t)node;
                return false;
            }
        } else if (index == AMR_CAN_IDX_CONTROLWORD) {
            if (!op_en) {
                /* 还没使能 ⇒ 这条控制字只可能是"使能"。
                   **不许同时要"新设定值"**：还没使能就想跑，是无意义的组合。 */
                if (want_run) {
                    s_sdo_block = "not-OP_EN";
                    s_sdo_bad_node = (uint8_t)node;
                    return false;
                }
                if ((int32_t)tgt != 0) {
                    s_sdo_block = "tgt!=0";
                    s_sdo_bad_node = (uint8_t)node;
                    return false;
                }
            }
            /* 已使能 ⇒ 运行态调整（要 / 不要新设定值）都允许；
               模式已在上面的通用检查里确认过。 */
        } else {
            /* `0x60FF`：**必须已经使能**才谈得上"转" —— 方向与使能类**正好相反**。
               一条判据打天下必然在这一阶段翻车，这就是要分开的原因。
               ⚠️ 幅值上限是**最后一道拦**：上限写错一位的指令本该被驱动器拒收，
                  但"它会拒收"是它的行为、不是我们的保证。 */
            const int32_t v   = (int32_t)value;
            const int32_t lim = (int32_t)sdo_vel_limit((uint8_t)node);

            if (!op_en) {
                s_sdo_block = "not-OP_EN";
                s_sdo_bad_node = (uint8_t)node;
                return false;
            }
            if ((v > lim) || (v < -lim)) {
                s_sdo_block = "over-limit";
                s_sdo_bad_node = (uint8_t)node;
                return false;
            }
        }
    }

    s_sdo_bad_node = 0u;
    s_sdo_block = "ok";
    return true;
}

/**
 * @brief 打一个"只读对象"的读数，**读不到就说明为什么**。
 *
 * ⚠️ 三态必须分开：
 *      `--`            还没问过 / 没有回应
 *      `ABORT(0x…)`    驱动器说"没这个对象"（**这本身就是答案**）
 *      数值            真的读到了（哪怕它是 0）
 *    把前两者打成 `0` 就会和"真的是 0"混起来 —— 这个毛病本项目已经栽过几次。
 */
static void print_sdo_obj(uint8_t node, uint16_t index, const char *label)
{
    const int slot = sdo_slot_get(node, index);

    printf("%s=", label);

    if (slot < 0) {
        printf("--");
        return;
    }
    if (s_sdo_val[slot].abort != 0u) {
        printf("ABORT(0x%08lX)", (unsigned long)s_sdo_val[slot].abort);
        return;
    }
    if (!s_sdo_val[slot].has_val) {
        printf("--");
        return;
    }

    printf("%ld", sdo_signed(s_sdo_val[slot].raw, s_sdo_val[slot].size));

    /* 位置/速度顺手给出换算值：省得每次心算，也免得把 inc 当成转。 */
    if (index == AMR_CAN_IDX_POS) {
        printf("(");
        print_milli(inc_to_mrev((int32_t)s_sdo_val[slot].raw), "rev");
        printf(")");
    } else if (index == AMR_CAN_IDX_VEL_ACTUAL) {
        printf("(");
        print_milli(raw_to_mrpm((int32_t)s_sdo_val[slot].raw), "rpm");
        printf(")");
    }
}

/**
 * @brief 把状态字 `0x6041` 打成"原始值 + 能直接下判断的几位"。
 *
 * 只挑这三位，因为它们直接回答"为什么不动"（位定义见 can-protocol.md 附录 A.2）：
 *
 *   bit3 **FAULT**        故障置位 —— 那就得去看 EMCY 的错误码
 *   bit1  SW_ON           上电（出力级已打开）—— **中间态，不是终点**
 *   bit2  OP_EN           **运行使能** —— 这一位起来才算使能完成
 *   bit6 **SWITCH_ON_DIS** 上电禁止 —— 上电后的正常初始态
 *
 * 完整位定义（就绪 / 动力电输入 / 快速停止 / 警告 / 限位 / 跟随误差 / 原点找到…）
 * 在附录 A.2，需要时再展开，不要在这行里堆满。
 */
static void print_sw(uint16_t sw)
{
    printf("0x%04X(", (unsigned)sw);

    if ((sw & AMR_CAN_SW_FAULT) != 0u)      { printf("FAULT "); }
    if ((sw & AMR_CAN_SW_OP_ENABLED) != 0u) { printf("OP_EN "); }
    if (((sw & AMR_CAN_SW_SWITCHED_ON) != 0u) &&
        ((sw & AMR_CAN_SW_OP_ENABLED) == 0u)) { printf("SW_ON "); }
    if ((sw & 0x0040u) != 0u)               { printf("SWITCH_ON_DIS "); }

    printf(")");
}

/**
 * @brief 把一个 ID 记进直方图（bring-up 用，见 s_can_hist 的说明）。
 *
 * 槽位满时**顶掉计数最少的那个**，而且只在它"还不值钱"（< 2 次）时才顶。
 * 这不是随便选的取舍：bring-up 关心的是"谁是常客"，所以宁可漏掉一个
 * 只出现一次的生面孔，也不能打乱正在统计的常客。
 */
static void can_hist_bump(uint32_t id)
{
    unsigned i;
    unsigned victim = 0u;

    for (i = 0u; i < AMR_CAN_HIST_SLOTS; i++) {
        if ((s_can_hist[i].n > 0u) && (s_can_hist[i].id == id)) {
            s_can_hist[i].n++;
            return;
        }
        if (s_can_hist[i].n < s_can_hist[victim].n) {
            victim = i;
        }
    }

    if (s_can_hist[victim].n < 2u) {
        s_can_hist[victim].id = id;
        s_can_hist[victim].n  = 1u;
    }
}

/* ------------------------------------------------------------------ */
/* 正式栈的绑定                                                        */
/* ------------------------------------------------------------------ */

/**
 * 把 L1 帧层的发送口接到真实 CAN 驱动上。
 *
 * ⚠️ 这里是**注入函数指针**，而不是让 `canopen.c` 直接调 `amr_can_bus_send`：
 *    后者依赖 STM32 HAL，一旦直接调，帧层就永远进不了 PC 单测 ——
 *    而帧层要测的恰恰是台架上最难看出来、又最好测的东西（报文字节序、
 *    SDO 超时与重试）。单测里把发送口换成假实现即可
 *    （见 tests/unit/test_canopen.c）。
 */
static const amr_canopen_bus_ops_t s_canopen_ops = {
    .send = amr_can_bus_send, .send_pair = amr_can_bus_send_pair,
    .send_result = amr_can_bus_send_result
};

/** 正式电机栈是否已接管 SDO 通道（置起后台架探针必须让位，见开关说明）。 */
static bool s_motor_owns_sdo;

#if AMR_MOTOR_AUTO_START
/** 正式电机使能序列是否已发起（只发一次）。 */
static bool s_motor_started;
#endif

/* ------------------------------------------------------------------
 * 台架脉冲（bring-up）—— 不需要 PC / ROS 参与的一种"让它自己动一下"
 *
 * 用途很具体：验证**整条链**（参数 → 差速解算 → 镜像 → RPDO3 → 电机 → 里程计）
 * 是不是通的。命令由本函数**自己**灌进 `cmd_snapshot`，走的仍是正式通道，
 * 没有旁路 —— 旁路验证不出"正式通道是否成立"。
 *
 * ⚠️ **它会让车真的往前开。** 打开之前必须**车轮悬空**。
 *    `AMR_BENCH_PULSE_MS = 0`（默认）时本段代码**完全不参与编译**。
 *
 * ⚠️ 停止**不靠本函数**：它只是在脉冲结束后**停止灌命令**，
 *    剩下的交给架构 —— 命令快照的 TTL 到期 ⇒ 运动环判 `NOCMD` ⇒ 主动发 0。
 *    这正是"命令 TTL + 主动归零"这套设计该有的样子，顺带被台架验证一次。
 *
 * ⚠️ 启动时刻刻意落在使能序列**之后**（NMT 后 11 s）：太早的话，
 *    电机还没进 `OP_EN`，运动环只会报 `MOTOR`，看不出链路的真实状态。
 * ------------------------------------------------------------------ */
/**
 * 台架脉冲**模式**。0 = 关闭（本段代码完全不参与编译）。
 *
 *   1 = **直行速度标定**：按速度表分段定速，每段 `AMR_BENCH_PHASE_MS`
 *       ⇒ 一次烧录就能读出各段斜率（日志每秒一行，`od` 的增量就是 mm/s），
 *         从而同时看**线性度**与那个 2.5% 的系统性偏差。
 *   2 = **原地转**：线速度 0、角速度固定。验证差分符号、轮距与 `od = 0`。
 *       （2026-10-08 已用模式 2 验证通过：`th` 正且单调、`od = 0`、车头往左摆）
 *   3 = **定距离（轮转标定）**：直行到里程计累计到 `AMR_BENCH_DIST_MM` 后停。
 *       **判据是轮子上的记号，不是日志**：胎面做一处记号，走 10 轮转后看记号
 *       回到原位**差多少度** —— 那个角度就是位置标度的误差
 *       （2.7% 会偏 **96°**；本链目前只该偏几度）。
 *       ⚠️ 日志里的 `od` 是**停下后的读数**（含停车滑行，里程计如实计入），
 *         用它当分子换算即可，因此**不受 200 ms 采样粒度影响**。
 *       ⚠️ 走完会**自己停**（不再灌命令 ⇒ TTL 到期 ⇒ 运动环发 0）。
 */
#define AMR_BENCH_PULSE_MODE    0

#if (AMR_BENCH_PULSE_MODE > 0)
#if (AMR_BENCH_PULSE_MODE == 1)
/** 直行标定速度表（mm/s）。⚠️ 每段都要落在整车限速内，否则会被等比限幅。 */
static const int32_t s_pulse_mm_s[] = { 100, 300, 500 };
#define AMR_BENCH_PHASE_COUNT   (sizeof(s_pulse_mm_s) / sizeof(s_pulse_mm_s[0]))
#endif

/** 每段时长（ms）。3 秒在日志里就是 3 行，斜率足够看出来。 */
#define AMR_BENCH_PHASE_MS      3000u

/** 原地转（模式 2）的角速度：mrad/s，正 = 逆时针。 */
#define AMR_BENCH_TURN_MRAD_S   1000

/* ---- 模式 3：定距离 ---------------------------------------------------- */

/** 目标距离：10 轮转 × 2πr（r = 100）= 6,283 mm。
 *  ⚠️ 用**轮转数**而不是"6,000 mm"这类整数：记号复位多少度是**直接可读**的，
 *     而 10 轮转正好把 1° 换算成 0.028% —— 远比日志能分辨的粒度细。 */
#define AMR_BENCH_DIST_MM       6283

/** 接近段 / 蠕行段速度（mm/s）。300 是标度已确认后的安全值（台架悬空）。 */
#define AMR_BENCH_APPROACH_MM_S 300
#define AMR_BENCH_CREEP_MM_S    100

/** 距目标这么近就降到蠕行 —— 目的只是把**停车点**收紧，让记号读起来干净。
 *  （真正的判据是"停下时 `od` 的读数 vs 记号角度"，滑行多几毫米不影响结论。） */
#define AMR_BENCH_CREEP_MM      300

/** 超时兜底（ms）。正常 6,283 mm ÷ 300 mm/s ≈ 21 s；给足 120 s。
 *  ⚠️ 没有它，一旦里程计不增长就是**无限转** —— 兜底本身要能独立终止。 */
#define AMR_BENCH_DIST_TIMEOUT_MS  120000u

static void bench_pulse_step(amr_time_us_t now)
{
    enum { PH_WAIT = 0, PH_RUN = 1, PH_DONE = 2 };
    static int           phase = PH_WAIT;
    static amr_time_us_t t_begin;
    static amr_time_us_t t_last_pub;
    static uint32_t      seq;

    if (phase == PH_WAIT) {
        if (xTaskGetTickCount() >=
            pdMS_TO_TICKS(AMR_CAN_NMT_DELAY_MS + AMR_CAN_SDO_DELAY_MS + 11000u)) {
            phase   = PH_RUN;
            t_begin = now;
        }
        return;
    }

    if (phase != PH_RUN) {
        return;
    }

    {
        cmd_chassis_t c;
        int32_t       v;
        const amr_time_us_t elapsed = amr_time_diff(now, t_begin);
#if (AMR_BENCH_PULSE_MODE != 3)
        const amr_time_us_t seg_us  = (amr_time_us_t)AMR_BENCH_PHASE_MS * 1000u;
#endif

#if (AMR_BENCH_PULSE_MODE == 2)
        /* 原地转：单段、线速度 0 */
        if (elapsed >= seg_us) {
            phase = PH_DONE;      /* 停止灌命令 ⇒ TTL 到期 ⇒ 运动环发 0 */
            return;
        }
        v = 0;
#elif (AMR_BENCH_PULSE_MODE == 3)
        /* 定距离：以**里程计**为终止判据。
           ⚠️ 必须有超时兜底：若里程计因任何原因不增长（反馈没接上、被限幅成 0），
              没有兜底就是**一直转下去** —— 台架悬空也照样是事故。 */
        if (elapsed >= (amr_time_us_t)AMR_BENCH_DIST_TIMEOUT_MS * 1000u) {
            phase = PH_DONE;
            return;
        }
        {
            amr_motion_status_t mo;

            amr_motion_read_status(&mo);
            if (mo.odom_distance >= (amr_mm_t)AMR_BENCH_DIST_MM) {
                phase = PH_DONE;  /* 到里程 ⇒ 停止灌命令 ⇒ 运动环发 0 */
                return;
            }
            v = ((mo.odom_distance + (amr_mm_t)AMR_BENCH_CREEP_MM
                  >= (amr_mm_t)AMR_BENCH_DIST_MM)
                 ? AMR_BENCH_CREEP_MM_S
                 : AMR_BENCH_APPROACH_MM_S);
        }
#else
        {
            const unsigned seg = (unsigned)(elapsed / seg_us);

            if (seg >= (unsigned)AMR_BENCH_PHASE_COUNT) {
                phase = PH_DONE;  /* 所有段跑完 ⇒ 同上 */
                return;
            }
            v = s_pulse_mm_s[seg];
        }
#endif

        /* 每 50 ms 重发一次：TTL 只有 200 ms，发慢了会中途被判过期 */
        if (amr_time_diff(now, t_last_pub) < 50000u) {
            return;
        }
        t_last_pub = now;

        c.linear  = v;
        c.angular = (AMR_BENCH_PULSE_MODE == 2) ? AMR_BENCH_TURN_MRAD_S : 0;
        c.mode    = CMD_MODE_VELOCITY;
        c.enable  = true;

        seq++;
        (void)cmd_snapshot_write_chassis(&c, seq, now, 200000u);
    }
}
#endif

static void canopen_tick(void)
{
    amr_can_frame_t f;
    unsigned        n;

    /* ------------------------------------------------------------------
     * 一次性 NMT Start（bring-up）。
     *
     * 背景：2026-10-08 台架，四台驱动器只在上电瞬间发了几帧就彻底静默。
     * CANopen 里"驱动器不发 PDO"最常见的原因就是**它停在 Pre-operational**
     * —— 而**只有 NMT 主站能把它推进 Operational**。原厂控制器一直充当
     * 这个角色，撤掉它之后，总线上就没有主站了。
     *
     * ⚠️ **NMT Start ≠ 使能，这一步不会让车动。**
     *    Operational 只表示"允许 PDO 通信"；要让功率级出力，还得走 CiA402
     *    的 `0x6040` 使能序列（06 → 07 → 0F），而本版**不发任何 PDO、
     *    不发 SDO**。所以这一步最坏的结果是"总线开始有数据"。
     *    何况车已架起悬空。
     *
     * ⚠️ node-id = 0 ⇒ **发给总线上所有节点**，四台一起进 Operational。
     *
     * 判据：驱动器接受后其 Heartbeat 数据字节应从 `0x7F`（Pre-op）变成
     *       `0x05`（Operational）—— 看 `[can]` 行的 `hb_last`。
     *
     * ⚠️ **这里刻意不打印**：本工程规定常规输出只有一个出口
     *    （DiagnosisTask，见 config/FreeRTOSConfig.h 的打印约定）。
     *    结果记进 s_can_nmt_state，由 diag_tick 那一行带出来。
     * ------------------------------------------------------------------ */
    if (!s_can_nmt_tried &&
        (xTaskGetTickCount() >= pdMS_TO_TICKS(AMR_CAN_NMT_DELAY_MS))) {
        static const uint8_t start_cmd[2] = { AMR_CAN_NMT_CMD_START, 0x00u };

        s_can_nmt_tried = true;
        s_can_nmt_state =
            (amr_can_bus_send(AMR_CAN_NMT_ID, start_cmd, 2u) == AMR_OK) ? 1u : 2u;
    }

    /* ------------------------------------------------------------------
     * SYNC —— 同步 PDO 的节拍（bring-up）。
     *
     * 依据：原厂 SYNC 99 Hz，而各节点 PDO 上报率也是 99 Hz
     * （can-protocol.md §1、§5）⇒ **那些 PDO 是同步的**。
     * 没有 SYNC，驱动器进了 Operational 也不会发 PDO。
     *
     * 顺序：**先 NMT Start，再开始发 SYNC** —— 反过来的话，驱动器还在
     * Pre-operational，SYNC 发了也没人理。
     *
     * ⚠️ **SYNC 不会让车动**：它只是"把当前已收到的 RPDO 值应用一次"的节拍。
     *    一来我们**从不发 RPDO3（速度指令）**，二来 CiA402 的使能序列
     *    （`0x6040`：06 → 07 → 0F）**从未发出**，功率级根本没开。
     *    车已架起悬空，这一层是双保险。
     *
     * ⚠️ 若总线没有别的节点来 ACK，我们自己的 TEC 会累积、最终 bus-off ——
     *    那会体现在 `bo` 上，是**发现"总线其实没通"的可用信号**，不是噪声。
     * ------------------------------------------------------------------ */
    if (s_can_nmt_tried) {
        const TickType_t now = xTaskGetTickCount();

        if ((now - s_can_sync_last) >= pdMS_TO_TICKS(AMR_CAN_SYNC_PERIOD_MS)) {
            if (amr_can_bus_send(AMR_CAN_SYNC_ID, NULL, 0u) == AMR_OK) {
                s_can_sync_last = now;
                s_can_sync_count++;
            }
        }
    }

    /* ------------------------------------------------------------------
     * 正式栈的周期推进（本任务 1 ms）。
     *
     * ⚠️ **顺序有讲究**：先推进帧层的超时/重试，再推进设备层的状态机。
     *    反过来的话，"本拍刚发出去的请求"会在同一拍里被判超时。
     * ------------------------------------------------------------------ */
    {
        const amr_time_us_t us = now_us();

        amr_canopen_update(us);
        amr_motor_walk_estop(amr_safety_src_active(AMR_SSRC_ESTOP) ||
            (amr_safety_faults() & (FAULT_BIT_ESTOP|FAULT_BIT_SOFT_ESTOP))!=0u,
#if defined(AMR_ENABLE_STARTUP_SUPERVISOR) && AMR_ENABLE_STARTUP_SUPERVISOR
            amr_startup_walk_recovery_epoch(),us);
#else
            0u,us); /* legacy builds require MCU reset after intentional release */
#endif
        amr_motor_update(us);
        /* 里程计由**本**任务推进：位置反馈是这里写进去的，读也该由同一任务读，
           否则会读到"写到一半"的结构体（位置与速度来自不同帧）。 */
        amr_motion_update_odom(us);
        {
            static amr_drive_odometry_t odom;
            static amr_motor_status_t left,right;
            static amr_chassis_params_t params;
            static state_drive_odometry_t pose;
            taskENTER_CRITICAL();
            amr_motor_read_status(AMR_MOTOR_WALK_LEFT,&left);
            amr_motor_read_status(AMR_MOTOR_WALK_RIGHT,&right);
            amr_chassis_get_params(&params);
            const amr_time_us_t odom_now=now_us();
            taskEXIT_CRITICAL();
#if AMR_ENABLE_ODOM_GAP_BENCH
            const bool gap_safe=amr_safety_src_active(AMR_SSRC_ESTOP) &&
                !amr_safety_motion_enabled() && left.online && right.online &&
                left.velocity==0 && right.velocity==0 &&
                left.velocity_sdo==0 && right.velocity_sdo==0 &&
                left.target_cmd==0 && right.target_cmd==0;
            amr_odom_gap_bench_input(&g_odom_gap_bench,&left,us,gap_safe,&pose);
#endif
            /* Capture reference time after obtaining both feedback snapshots;
             * an earlier cycle time must not classify newer samples as future.
             * Keep strict freshness: do not clamp timestamps or relax TTL. */
            amr_drive_odom_capture(&odom,&left,&right,&params,odom_now,&pose);
#if AMR_ENABLE_ODOM_GAP_BENCH
            amr_odom_gap_bench_observe(&g_odom_gap_bench,&pose,us);
#endif
            state_snapshot_set_odometry(&pose);
        }
    }

    /* ------------------------------------------------------------------
     * 正式模式：NMT 之后再让电机栈接管（见 AMR_MOTOR_AUTO_START 的说明）。
     *
     * ⚠️ 必须**等 NMT**：驱动器上电停在 Pre-operational，此前的 SDO 探测
     *    实测就是"没响应、整张表错位一格"（见下方 OD 探测块的注释）。
     * ⚠️ 比探针再晚 500 ms 起，让最后一轮轮询先收完尾。
     * ------------------------------------------------------------------ */
#if AMR_MOTOR_AUTO_START
    if (!s_motor_started && s_can_nmt_tried &&
        (xTaskGetTickCount() >=
         pdMS_TO_TICKS(AMR_CAN_NMT_DELAY_MS + AMR_CAN_SDO_DELAY_MS + 500u))) {
        s_motor_started   = true;
        s_motor_owns_sdo  = true;      /* 从此 SDO 通道归正式栈独占 */
        /* ⚠️ **机构两台（node3/4）也在内**：通道已于 2026-10-08 读出
           （can-protocol.md §6.3.7：RPDO3 = `0x60FF` ⇒ 与行走轮同构）。
           它们由 `AMR_MOTOR_ALLOW_MECH_ROLES` 把关 —— 置 1 后**举升/旋转的
           功率级会被真正使能（开始保持力矩）**，是物理变化。
           失效安全：出厂模式是 `-3`/`-4`，序列会写 `0x6060=3` 并**回读** ⇒
             进不了模式 3 就停在"回读不符"报故障，不会使能、不会动作。 */
        (void)amr_motor_start((1u << AMR_MOTOR_WALK_LEFT) |
                              (1u << AMR_MOTOR_WALK_RIGHT) |
                              (1u << AMR_MOTOR_LIFT) |
                              (1u << AMR_MOTOR_ROTATE), now_us());
    }
#endif

#if (AMR_BENCH_PULSE_MODE > 0)
    /* ⚠️ 只在正式模式下发脉冲：探针模式下电机根本没使能，
       脉冲只会让运动环一直报 `MOTOR`，看到的不是链路状态而是配置错误。 */
    if (s_motor_owns_sdo) {
        bench_pulse_step(now_us());
    }
#endif

    /* ------------------------------------------------------------------
     * ⚠️ **运动态的安全联动**：只要"有一台被指令为非零速度"而安全不允许，
     *    立刻把它的设定值写回 0。
     *
     * 为什么这条不能省、也不能交给写闸代劳：
     *   写闸只在**写的那一刻**判定。脉冲发出去之后闸不会再被调用 ——
     *   **已经发出去的设定值不会自己归零。** 急停按下、防撞条触发锁存之后，
     *   驱动器仍会照着那个非零设定值继续跑。
     *   ⇒ **"发之前检查"与"发之后持续盯"是两件事，缺一个都不成立。**
     *
     * ⚠️ 这一步**不等响应、也不走写闸**（归零是关门方向，闸本来就无条件放行）。
     *    理由：这是应急路径，优先保证"发得出去"。它的响应只会更新 `0x60FF`
     *    那个槽 —— 而那个值此刻恰恰就是 0，不会造成误判。
     * ------------------------------------------------------------------ */
    if ((s_sdo_vel_node != 0u) && !amr_safety_motion_enabled()) {
        const uint8_t node = s_sdo_vel_node;

        if (s_sdo_safe_zero_step == 0u) {
            s_sdo_safe_zero_step = 1u;
        }

        if (s_sdo_safe_zero_step == 1u) {
            /* ⚠️ 第 1 步必须是 **`RPDO3 = 0`**：设定值真正待的地方是那个接收缓冲，
               走 SDO 写 `0x60FF` 会被它覆盖。**应急路径更不能走错通道** ——
               走错了就会"看起来发了归零，实际驱动器照旧跑"。 */
            const uint8_t pdo[4] = { 0u, 0u, 0u, 0u };

            if (amr_can_bus_send((uint32_t)(AMR_CAN_RPDO3_BASE + node),
                                 pdo, 4u) == AMR_OK) {
                s_sdo_safe_zero_step++;
            }
        } else {
            /* ⚠️ 第 2/3 步：撤掉再置起 bit4（新设定值）—— 若驱动器按**上升沿**
               识别"新设定值"，只把 0 放进缓冲而不重置换位，**那个 0 不会被采纳**。
               ⚠️ 这说明"停"和"转"用的是同一条机制：**能启动的机制才停得住。** */
            const uint32_t cw    = (s_sdo_safe_zero_step == 2u) ? AMR_CAN_CW_LOCK
                                                                : AMR_CAN_CW_RUN;
            uint8_t        req[8] = { 0u, 0u, 0u, 0u, 0u, 0u, 0u, 0u };

            req[0] = AMR_CAN_SDO_DL_SIZE2;                     /* U16，2 字节 */
            req[1] = (uint8_t)(AMR_CAN_IDX_CONTROLWORD & 0xFFu);
            req[2] = (uint8_t)(AMR_CAN_IDX_CONTROLWORD >> 8);
            req[4] = (uint8_t)(cw & 0xFFu);

            if (amr_can_bus_send((uint32_t)(AMR_CAN_SDO_REQ_BASE + node),
                                 req, 8u) == AMR_OK) {
                if (s_sdo_safe_zero_step >= 3u) {
                    s_sdo_vel_node       = 0u;   /* 三步做完，解除 */
                    s_sdo_safe_zero_step = 0u;
                } else {
                    s_sdo_safe_zero_step++;
                }
            }
        }
        /* 发送失败（邮箱满）就下一拍再来 —— 应急路径宁可重试，也不准跳过。 */
    }

    /* ------------------------------------------------------------------
     * OD 探测：一项一项读 PDO 映射。**跑在脚本之前** —— 脚本与常态回读
     * 都等它做完，所以它在飞的时候总线上只有它，响应归属没有歧义。
     * ------------------------------------------------------------------ */
    if (!s_od_probe_done && s_can_nmt_tried && !s_motor_owns_sdo &&
        (xTaskGetTickCount() >=
         pdMS_TO_TICKS(AMR_CAN_NMT_DELAY_MS + AMR_CAN_SDO_DELAY_MS))) {
        const TickType_t tick_now = xTaskGetTickCount();

        /* ⚠️ 探测也**必须等 NMT 之后**再开始。上一版漏了这条门槛，第一次请求
           在总线还没起来时就发了出去 ⇒ 没响应 ⇒ 超时 ⇒ 从此整张表错位一格。 */
        if (s_can_sdo_await != AMR_SDO_AWAIT_NONE) {
            if ((tick_now - s_sdo_await_since) >=
                pdMS_TO_TICKS(AMR_OD_PROBE_TIMEOUT_MS)) {
                s_can_sdo_await  = AMR_SDO_AWAIT_NONE;   /* 超时：放弃这一项 */
                s_od_probe_await = -1;
                s_od_probe_next++;
            }
        } else if (s_od_probe_next >= AMR_OD_PROBE_COUNT) {
            s_od_probe_done = true;                      /* 探测结束，放脚本 */
        } else if ((tick_now - s_od_probe_last) >=
                   pdMS_TO_TICKS(AMR_OD_PROBE_GAP_MS)) {
            const uint8_t req[8] = {
                AMR_CAN_SDO_UPLOAD_REQ,
                (uint8_t)(s_od_probe[s_od_probe_next].index & 0xFFu),
                (uint8_t)(s_od_probe[s_od_probe_next].index >> 8),
                s_od_probe[s_od_probe_next].sub,  /* ← 全工程唯一用到子索引的地方 */
                0x00u, 0x00u, 0x00u, 0x00u
            };

            if (amr_can_bus_send((uint32_t)(AMR_CAN_SDO_REQ_BASE +
                                            s_od_probe[s_od_probe_next].node),
                                 req, 8u) == AMR_OK) {
                s_od_probe_await  = (int)s_od_probe_next;
                s_can_sdo_await   = AMR_SDO_AWAIT_POLL;
                s_sdo_await_since = tick_now;
                s_od_probe_last   = tick_now;
            }
        }
    }

    /* ------------------------------------------------------------------
     * SDO 脚本推进：**严格串行 —— 上一步响应回来了才发下一步**（bring-up）。
     *
     * ⚠️ 为什么必须串行（实测教训）：写闸的判据**全部来自读回来的值**，
     *    而"不等响应就往下冲"会让写步拿到**过期的值** —— 实测闸看到的是
     *    **上电时**的状态字 `0x5637`（bit2 = OP_EN），据此把"改模式"永久挡掉，
     *    可实际上"松轴"早就把它拉出来了。**判据用了旧值，闸就成了随机数。**
     *
     * ⚠️ 一步一发（不是一拍一发）：邮箱只有 3 个，抢发会失败。串行顺带把
     *    "同一 (节点,索引) 在脚本里出现多次"的响应归属问题也解决了 ——
     *    **只有一个请求在飞，响应必然属于它。**
     *
     * ⚠️ 每一步是读还是写由脚本给出；**凡是写，先过 `sdo_write_allowed()`**。
     *    被闸住的那一步**跳过并记因**，而不是"先写下去再说"。
     * ------------------------------------------------------------------ */
    if (s_can_nmt_tried && s_od_probe_done && !s_motor_owns_sdo &&
        (s_can_sdo_done < AMR_SDO_SCRIPT_LEN) &&
        (xTaskGetTickCount() >=
         pdMS_TO_TICKS(AMR_CAN_NMT_DELAY_MS + AMR_CAN_SDO_DELAY_MS))) {
        const TickType_t tick_now = xTaskGetTickCount();

        /* 响应超时：解除"在等"，让脚本继续走。
           ⚠️ 继续走之后闸会基于"手上已有的值"判定 —— 缺值就挡住，是安全方向；
              而"某个节点不回 SDO"这个结论本来就是要打出来的诊断。 */
        if ((s_can_sdo_await != AMR_SDO_AWAIT_NONE) &&
            ((tick_now - s_sdo_await_since) >=
             pdMS_TO_TICKS(AMR_SDO_RESP_TIMEOUT_MS))) {
            if (s_can_sdo_await >= 0) {      /* 回读超时不记脚本结果 */
                s_sdo_result[(unsigned)s_can_sdo_await] = AMR_SDO_RES_TIMEOUT;
            }
            s_can_sdo_await = AMR_SDO_AWAIT_NONE;
        }

        while ((s_can_sdo_await == AMR_SDO_AWAIT_NONE) &&
               (s_can_sdo_done < AMR_SDO_SCRIPT_LEN)) {
            const unsigned step = s_can_sdo_done;
            const uint16_t idx  = s_sdo_script[step].index;
            uint8_t        req[8];

            /* ---- 等待步：不发任何东西，只计时 ----
               ⚠️ **不占 SDO 通道**（`await` 保持空闲）⇒ 回读能在这段时间里跑，
                  正好用来盯"持续 N 秒"期间的状态字和反馈。 */
            if (s_sdo_script[step].op == AMR_SDO_OP_WAIT) {
                if (s_sdo_wait_started == 0u) {
                    s_sdo_wait_started = tick_now;
                }
                if ((tick_now - s_sdo_wait_started) <
                    pdMS_TO_TICKS(s_sdo_script[step].value)) {
                    break;                          /* 时间没到，本拍不动 */
                }
                s_sdo_wait_started = 0u;
                s_can_sdo_done++;
                continue;
            }

            /* ---- 等到"真的使能"为止 ----
             *
             * ⚠️ 实测教训：`0x0F` 驱动器回了"写成功"，状态字却还是 `0x4233`
             *    （Switched on）—— 它是**稍后**才进 `OP_EN` 的。脚本不等就走，
             *    运动指令的闸看到旧状态 ⇒ `not-OP_EN` 挡掉，**使能全 OK、运动全 BLOCK**。
             *
             * ⚠️ 但**必须有超时**：真没进 `OP_EN` 时，脚本要能走完并把
             *    `not-OP_EN` 打出来 —— 那是结论，不是要藏的失败。 */
            if (s_sdo_script[step].op == AMR_SDO_OP_WAIT_ENABLED) {
                if (s_sdo_wait_started == 0u) {
                    s_sdo_wait_started = tick_now;
                }

                if (sdo_node_op_enabled(s_sdo_script[step].node) ||
                    ((tick_now - s_sdo_wait_started) >=
                     pdMS_TO_TICKS(s_sdo_script[step].value))) {
                    s_sdo_wait_started = 0u;
                    s_can_sdo_done++;
                    continue;
                }

                /* ---- 还没等到：**自己去读** ----
                 * ⚠️ 这一条是被实测逼出来的：等待步原先只"看"常态回读的结果，
                 *    而回读清单有 8 项 × 250 ms ⇒ 状态字每 2 s 才刷一次，
                 *    等待的 2 s 超时**正好在它刷新之前到期** —— 于是拿着
                 *    `0x4233` 这个旧值判定，运动指令又被 `not-OP_EN` 挡掉。
                 *    ⇒ **判据依赖哪个量，等待就负责刷新哪个量；靠别人刷就是赌时序。** */
                {
                    const uint8_t node = s_sdo_script[step].node;
                    const uint8_t req[8] = {
                        AMR_CAN_SDO_UPLOAD_REQ,
                        (uint8_t)(AMR_CAN_IDX_STATUSWORD & 0xFFu),
                        (uint8_t)(AMR_CAN_IDX_STATUSWORD >> 8),
                        0x00u, 0x00u, 0x00u, 0x00u, 0x00u
                    };

                    if (amr_can_bus_send((uint32_t)(AMR_CAN_SDO_REQ_BASE + node),
                                         req, 8u) == AMR_OK) {
                        s_can_sdo_await   = AMR_SDO_AWAIT_POLL;
                        s_sdo_await_since = tick_now;
                    }
                }
                break;                              /* 本拍先等这次读的结果 */
            }

            if (s_sdo_script[step].op == AMR_SDO_OP_DN) {
                const bool blocked =
                    !sdo_write_allowed(s_sdo_script[step].node, idx,
                                       s_sdo_script[step].value);

                /* ---- "还不知道" ⇒ **重读、重试**，不能当成"不成立" ----
                 * ⚠️ 判据缺数据（`no-sw`/`no-tgt`/`no-mode`）时，正确动作是
                 *    **把那个量读回来再判一次**。实测代价：一次瞬时的读失败
                 *    让那一步被**永久**跳过，整条脚本白跑。 */
                if (blocked && (s_sdo_need_index != 0u) &&
                    (s_sdo_retry[step] < AMR_SDO_RETRY_MAX)) {
                    const uint8_t rreq[8] = {
                        AMR_CAN_SDO_UPLOAD_REQ,
                        (uint8_t)(s_sdo_need_index & 0xFFu),
                        (uint8_t)(s_sdo_need_index >> 8),
                        0x00u, 0x00u, 0x00u, 0x00u, 0x00u
                    };

                    s_sdo_retry[step]++;

                    if (amr_can_bus_send((uint32_t)(AMR_CAN_SDO_REQ_BASE +
                                                    s_sdo_bad_node),
                                         rreq, 8u) == AMR_OK) {
                        s_can_sdo_await   = AMR_SDO_AWAIT_POLL;
                        s_sdo_await_since = tick_now;
                    }
                    break;                      /* 本拍不推进，下一拍再判 */
                }

                if (blocked) {
                    s_sdo_result[step] = AMR_SDO_RES_BLOCKED;
                }

                /* 记下判定现场。放在判完**之后**、发之前 —— 这中间不动总线，
                   所以记下的就是闸当时看到的值，且**带上"是哪个节点"**。 */
                sdo_gate_snapshot(step);

                if (s_sdo_result[step] == AMR_SDO_RES_BLOCKED) {
                    s_can_sdo_done++;
                    continue;                   /* 判据不成立 ⇒ 放弃这一步 */
                }
            }

            /* ---- RPDO3：**速度设定值唯一生效的通道** ----
             *
             * ⚠️ 为什么还得走它：SDO 写 `0x60FF` **被接受**、**随即被覆盖**
             *    （脉冲期间回读 `tgt=0`，实测）。设定值属于 PDO 通道。
             *
             * ⚠️ 走的是**同一套闸**：把它当成"写 `0x60FF`"来判 —— 它本质上
             *    就是那条写，只是换了个通道。**通道换了，判据不该换。** */
            if (s_sdo_script[step].op == AMR_SDO_OP_RPDO3) {
                uint8_t req[4];
                const uint32_t v = s_sdo_script[step].value;

                if (!sdo_write_allowed(s_sdo_script[step].node,
                                       AMR_CAN_IDX_TGT_VEL, v)) {
                    s_sdo_result[step] = AMR_SDO_RES_BLOCKED;
                    sdo_gate_snapshot(step);
                    s_can_sdo_done++;
                    continue;
                }

                req[0] = (uint8_t)(v & 0xFFu);          /* 小端，与 `0x1602:1` 的映射一致 */
                req[1] = (uint8_t)((v >> 8) & 0xFFu);
                req[2] = (uint8_t)((v >> 16) & 0xFFu);
                req[3] = (uint8_t)((v >> 24) & 0xFFu);

                if (amr_can_bus_send((uint32_t)(AMR_CAN_RPDO3_BASE +
                                                s_sdo_script[step].node),
                                     req, 4u) == AMR_OK) {
                    s_sdo_result[step] = AMR_SDO_RES_SENT;
                    s_can_sdo_done++;

                    /* 记住"哪一台被指令为非零速度"—— 应急归零要靠它。 */
                    s_sdo_vel_node = ((int32_t)v != 0) ? s_sdo_script[step].node
                                                       : 0u;
                }
                break;          /* PDO 没有响应可等，本拍到此为止 */
            }

            if (s_sdo_script[step].op == AMR_SDO_OP_DN) {
                const uint8_t  size = sdo_write_size(idx);
                const uint32_t val  = s_sdo_script[step].value;
                unsigned       j;

                /* 加速下载：说明符按"数据占几字节"选，随后是 2 字节数据域，
                   不用的高位补 0（小端，低字节在前）。 */
                req[0] = (size == 1u) ? AMR_CAN_SDO_DL_SIZE1
                       : ((size == 2u) ? AMR_CAN_SDO_DL_SIZE2
                                       : AMR_CAN_SDO_DL_SIZE4);
                req[1] = (uint8_t)(idx & 0xFFu);
                req[2] = (uint8_t)(idx >> 8);
                req[3] = 0x00u;                             /* 子索引 */

                for (j = 0u; j < 4u; j++) {
                    req[4u + j] = (j < (unsigned)size) ? (uint8_t)(val >> (8u * j))
                                                       : 0x00u;
                }
            } else {
                req[0] = AMR_CAN_SDO_UPLOAD_REQ;
                req[1] = (uint8_t)(idx & 0xFFu);
                req[2] = (uint8_t)(idx >> 8);
                req[3] = 0x00u;
                req[4] = 0x00u;
                req[5] = 0x00u;
                req[6] = 0x00u;
                req[7] = 0x00u;
            }

            if (amr_can_bus_send((uint32_t)(AMR_CAN_SDO_REQ_BASE +
                                            s_sdo_script[step].node),
                                 req, 8u) == AMR_OK) {
                s_sdo_result[step] = AMR_SDO_RES_SENT;
                s_can_sdo_done++;
                s_can_sdo_await   = (int)step;   /* 串行：等它的响应 */
                s_sdo_await_since = tick_now;

                /* 记住"现在哪一台被指令为非零速度" —— 安全联动要靠它把
                   已经发出去的设定值撤回来（写闸只管"发之前"那一下）。 */
                if (idx == AMR_CAN_IDX_TGT_VEL) {
                    s_sdo_vel_node = ((int32_t)s_sdo_script[step].value != 0)
                                   ? s_sdo_script[step].node : 0u;
                }
            } else {
                break;              /* 邮箱满：本步不推进，下一拍重试 */
            }
        }
    }

    /* ------------------------------------------------------------------
     * 脚本走完之后：**周期性回读状态字**，让显示始终是当前状态。
     *
     * ⚠️ 轮询只读 `0x6041`，不发任何写 —— 它是**观察**，不是控制。
     *    所以它不需要过写闸，也不会改变驱动器状态。
     *
     * ⚠️ 与串行脚本互斥：`s_can_sdo_await >= 0` 时（某一步正等响应）不发，
     *    免得两条 SDO 请求同时在飞、响应归属说不清。
     * ------------------------------------------------------------------ */
    /* 常态回读只在**纯等待步**里跑（`WAIT`）。
       ⚠️ `WAIT_ENABLED` **不列进来**：那一步自带针对性读请求，
          再叠加常态回读只会让两者抢同一个通道、还把刷新周期拖长。 */
    const bool in_wait_step =
        (s_can_sdo_done < AMR_SDO_SCRIPT_LEN) &&
        (s_sdo_script[s_can_sdo_done].op == AMR_SDO_OP_WAIT);

    if (s_od_probe_done && !s_motor_owns_sdo &&
        (s_can_sdo_await == AMR_SDO_AWAIT_NONE) &&
        ((s_can_sdo_done >= AMR_SDO_SCRIPT_LEN) || in_wait_step)) {
        const TickType_t tick_now = xTaskGetTickCount();

        if ((tick_now - s_sdo_poll_last) >= pdMS_TO_TICKS(AMR_SDO_POLL_PERIOD_MS)) {
            const uint8_t node = s_sdo_poll[s_sdo_poll_next].node;
            const uint16_t idx = s_sdo_poll[s_sdo_poll_next].index;
            const uint8_t req[8] = {
                AMR_CAN_SDO_UPLOAD_REQ,
                (uint8_t)(idx & 0xFFu),
                (uint8_t)(idx >> 8),
                0x00u, 0x00u, 0x00u, 0x00u, 0x00u
            };

            if (amr_can_bus_send((uint32_t)(AMR_CAN_SDO_REQ_BASE + node),
                                 req, 8u) == AMR_OK) {
                s_sdo_poll_last   = tick_now;
                s_sdo_poll_next   = (s_sdo_poll_next + 1u) % AMR_SDO_POLL_COUNT;
                s_can_sdo_await   = AMR_SDO_AWAIT_POLL;  /* 占住通道 */
                s_sdo_await_since = tick_now;
            }
        }
    }

    for (n = 0u; n < AMR_CAN_DRAIN_MAX; n++) {
        uint8_t  node;
        unsigned i;

        if (!amr_can_bus_recv(&f)) {
            break;
        }

        can_hist_bump(f.id);

        /* 正式栈也吃同一帧：COB-ID 路由 / SDO 客户端 / TPDO2 / 心跳 / EMCY。
           ⚠️ 与下面的台架解析**并存而不冲突** —— 两套都只读不写。
              真正需要互斥的是 **SDO 通道**（见 AMR_MOTOR_AUTO_START 的说明）。 */
        amr_canopen_rx(&f, now_us());

        /* 记下最近一帧 `0x70x` 的**原始载荷**。
           目的很具体：抓包显示 `0x701~0x704` 是 DLC4、数据 `01 00`，
           而标准 CANopen 心跳是 **DLC 1**（`00` boot-up / `7F` Pre-op /
           `05` Operational）。到底是截图看错了，还是这四台根本不发心跳，
           必须由固件自己给答案 —— 这决定了"`hb=F` 能否代表在线"。 */
        if ((f.id >= AMR_CAN_HB_BASE) && (f.id <= AMR_CAN_HB_ID_MAX)) {
            s_can_hb_last.id  = f.id;
            s_can_hb_last.dlc = f.dlc;
            for (i = 0u; i < AMR_CAN_DLC_MAX; i++) {
                s_can_hb_last.d[i] = (i < (unsigned)f.dlc) ? f.data[i] : 0u;
            }
            s_can_hb_last_seen = true;
        }

        /* TPDO2 反馈（0x281~0x284）：解出实际位置与实际速度。
           字节序与字段划分见文件上方 AMR_CAN_TPD2_BASE 的说明。 */
        if ((f.id >= AMR_CAN_TPD2_BASE) && (f.id <= AMR_CAN_TPD2_MAX)) {
            const unsigned idx = (unsigned)(f.id - AMR_CAN_TPD2_BASE);

            if ((f.dlc >= 8u) && (idx < AMR_CAN_TPD2_NODES)) {
                const uint32_t p = (uint32_t)f.data[0]
                                 | ((uint32_t)f.data[1] << 8)
                                 | ((uint32_t)f.data[2] << 16)
                                 | ((uint32_t)f.data[3] << 24);
                const uint32_t v = (uint32_t)f.data[4]
                                 | ((uint32_t)f.data[5] << 8)
                                 | ((uint32_t)f.data[6] << 16)
                                 | ((uint32_t)f.data[7] << 24);

                s_can_tpd2[idx].pos_inc = (int32_t)p;
                s_can_tpd2[idx].spd_raw = (int32_t)v;
                s_can_tpd2[idx].seen    = true;
            }
        }

        /* SDO 响应（0x581~0x584）：按 **(节点, 索引)** 落到结果表里。
           三种说明符分开处理：
             `0x4F`/`0x4B`/`0x43`  上传响应 → 存值（1/2/4 字节由说明符给出）
             `0x60`                下载响应 → 标记"写被接受"
             `0x80`                中止响应 → **存中止码**（写被拒的现场证据） */
        if ((f.id > AMR_CAN_SDO_RSP_BASE) &&
            (f.id <= (AMR_CAN_SDO_RSP_BASE + AMR_CAN_TPD2_NODES)) &&
            (f.dlc >= 8u)) {
            const uint8_t  rsp_node = (uint8_t)(f.id - AMR_CAN_SDO_RSP_BASE);
            const uint16_t rsp_idx  = (uint16_t)((uint16_t)f.data[1] |
                                                 ((uint16_t)f.data[2] << 8));
            const int      slot     = sdo_slot_touch(rsp_node, rsp_idx);

            /* 串行契约：**收到响应就解除"在等"**，脚本才能发下一步。
               ⚠️ 中止响应（`0x80`）同样是"响应" —— 收到它就该往下走，否则会白等
                  到超时；而中止码会被记进结果表，不会丢。 */
            /* ---- 探测响应：**按 (节点, 索引, 子索引) 精确匹配** ----
             *
             * ⚠️ 这里的"精确"不是洁癖：超时会让"只有一个请求在飞"这个前提失效，
             *    迟到的响应本来会落到**下一项**上、把整张表错位一格（实测踩过）。
             *    ⇒ **不匹配的响应一律丢弃、绝不推进** —— 宁可留一个 `--`，
             *      也不要一张看着有值、其实整体串了位的表。 */
            if (!s_od_probe_done) {
                if ((s_od_probe_await >= 0) &&
                    (s_od_probe[s_od_probe_await].node  == rsp_node) &&
                    (s_od_probe[s_od_probe_await].index == rsp_idx) &&
                    (s_od_probe[s_od_probe_await].sub   == f.data[3])) {
                    uint8_t size = 0u;

                    if (f.data[0] == AMR_CAN_SDO_UPLOAD_RSP1)      { size = 1u; }
                    else if (f.data[0] == AMR_CAN_SDO_UPLOAD_RSP2) { size = 2u; }
                    else if (f.data[0] == AMR_CAN_SDO_UPLOAD_RSP4) { size = 4u; }

                    s_od_probe_val[s_od_probe_await].got  = true;
                    s_od_probe_val[s_od_probe_await].size = size;
                    s_od_probe_val[s_od_probe_await].raw =
                          (uint32_t)f.data[4]
                        | ((uint32_t)f.data[5] << 8)
                        | ((uint32_t)f.data[6] << 16)
                        | ((uint32_t)f.data[7] << 24);
                    s_od_probe_val[s_od_probe_await].abort =
                          (f.data[0] == AMR_CAN_SDO_ABORT_RSP)
                        ? s_od_probe_val[s_od_probe_await].raw : 0u;

                    s_od_probe_next  = (unsigned)s_od_probe_await + 1u;
                    s_od_probe_await = -1;
                    s_can_sdo_await  = AMR_SDO_AWAIT_NONE;
                }
            } else if (s_can_sdo_await == AMR_SDO_AWAIT_POLL) {
                /* 串行契约保证"在飞的只有它"，所以不必比对节点/索引 ——
                   下一个问题是"索引写死成状态字"那样，加一个回读对象就漏一个响应。 */
                s_can_sdo_await = AMR_SDO_AWAIT_NONE;
            } else if ((s_can_sdo_await >= 0) &&
                       (s_sdo_script[(unsigned)s_can_sdo_await].node  == rsp_node) &&
                       (s_sdo_script[(unsigned)s_can_sdo_await].index == rsp_idx)) {
                s_can_sdo_await = AMR_SDO_AWAIT_NONE;
            }

            if (slot >= 0) {
                if (f.data[0] == AMR_CAN_SDO_ABORT_RSP) {
                    s_sdo_val[slot].abort = (uint32_t)f.data[4]
                                          | ((uint32_t)f.data[5] << 8)
                                          | ((uint32_t)f.data[6] << 16)
                                          | ((uint32_t)f.data[7] << 24);
                } else if (f.data[0] == AMR_CAN_SDO_DOWNLOAD_RSP) {
                    s_sdo_val[slot].acked = true;
                } else {
                    /* 数据字节数**由响应说明符给出**，不能假设都是 2：
                       0x4F=1（如 0x6060 的 I8）、0x4B=2（如 0x6041 的 U16）、
                       0x43=4（如 0x60FF 的 I32）。 */
                    uint8_t size = 0u;

                    if (f.data[0] == AMR_CAN_SDO_UPLOAD_RSP1) {
                        size = 1u;
                    } else if (f.data[0] == AMR_CAN_SDO_UPLOAD_RSP2) {
                        size = 2u;
                    } else if (f.data[0] == AMR_CAN_SDO_UPLOAD_RSP4) {
                        size = 4u;
                    }

                    if (size != 0u) {
                        uint32_t raw = 0u;
                        unsigned j;

                        for (j = 0u; (j < (unsigned)size) && (j < 4u); j++) {
                            raw |= (uint32_t)f.data[4u + j] << (8u * j);
                        }

                        s_sdo_val[slot].raw     = raw;   /* 回读覆盖 ⇒ 显示的是最新一次 */
                        s_sdo_val[slot].size    = size;
                        s_sdo_val[slot].has_val = true;
                        s_sdo_val[slot].abort   = 0u;
                    }
                }
            }
        }

        /* EMCY（`0x080`+node）：只留**最近一条**的完整载荷。
           bring-up 时这条比什么都重要 —— 驱动器报什么故障，答案就在
           前两个字节（错误码，小端）与第 3 字节（错误寄存器）里。
           ⚠️ `0x080` 同时也是 SYNC 的 ID，靠 DLC 区分（SYNC 是 DLC 0）。 */
        if ((f.id >= AMR_CAN_EMCY_BASE) && (f.id <= AMR_CAN_EMCY_MAX) &&
            (f.dlc >= 1u)) {
            s_can_emcy.id  = f.id;
            s_can_emcy.dlc = f.dlc;
            for (i = 0u; i < AMR_CAN_DLC_MAX; i++) {
                s_can_emcy.d[i] = (i < (unsigned)f.dlc) ? f.data[i] : 0u;
            }
            s_can_emcy_seen = true;
        }

        /* SYNC 只说明"总线还活着、有人在发"，本身不携带信息，不计数。 */
        if ((f.id == AMR_CAN_SYNC_ID) && (f.dlc == 0u)) {
            continue;
        }

        /* Heartbeat：node = id - 0x700，bit(node-1) 置位。
           对 node1/2（行走）尤其重要 —— 它们静止时**完全沉默**，
           不靠心跳就无从知道驱动器还在不在（can-protocol.md §5）。
           ⚠️ boot-up 与 heartbeat **共用同一个 COB-ID**，所以这一位只说明
              "露过面"，区分不了"刚上电"和"心跳还在跳" —— 这正是下面
              直方图要补的盲点。 */
        node = (uint8_t)(f.id - AMR_CAN_HB_BASE);
        if ((f.id >= (AMR_CAN_HB_BASE + AMR_CAN_HB_NODE_MIN)) &&
            (f.id <= (AMR_CAN_HB_BASE + AMR_CAN_HB_NODE_MAX)) &&
            (f.dlc >= 1u)) {
            s_can_hb_mask |= (uint8_t)(1u << (node - 1u));
        }
    }
}

/* ------------------------------------------------------------------ */
/* 事件日志的一次性 dump                                               */
/*                                                                     */
/* log_service 一直在往环形缓冲里记事件（启动、看门狗不健康、任务超期、 */
/* 故障置位…），但此前**没有任何出口** —— amr_log_get() 只有单测在用。  */
/* 这里把它接到"唯一的常规输出点"上，日志就跟着诊断行一起走网口了。     */
/*                                                                     */
/* 为什么延迟 3 秒才打、且只打一次：                                   */
/*   · 上电头几秒各任务刚起、事件还没记全，立刻打会漏掉启动过程的记录；  */
/*   · 它是"上次运行留下了什么"的快照，反复打只会把实时诊断行挤掉。     */
/*                                                                     */
/* ⚠️ 不要把 dump 放到故障处理路径上：它会淹没那次故障本身，            */
/*    而且 dump 的耗时可能拖垮调用它的任务（supervisor.c 那条"打印把   */
/*    任务周期拖长"的教训同样适用）。                                   */
/* ------------------------------------------------------------------ */

/** 启动后延迟多少毫秒 dump 一次事件日志。 */
#define AMR_LOG_DUMP_DELAY_MS   3000u

/** 是否已 dump 过（只打一次）。 */
static bool s_log_dumped;

static void log_dump(void)
{
    amr_log_entry_t e;
    uint32_t i;

    printf("[log] count=%lu overwritten=%lu\n",
           (unsigned long)amr_log_count(),
           (unsigned long)amr_log_overwritten());

    if (amr_log_overwritten() != 0u) {
        /* 非零就意味着下面这些条目**不是完整的**，别当成全量。 */
        printf("[log] !! 日志不全：最旧的 %lu 条已被覆盖\n",
               (unsigned long)amr_log_overwritten());
    }

    /* idx=0 最新，往大走越来越旧 —— 所以打出来是**倒序**的（新的在前）。 */
    for (i = 0u; amr_log_get(i, &e); i++) {
        printf("[log] #%02lu t=%lums lv=%u ev=0x%04X a=%lu b=%lu\n",
               (unsigned long)i,
               (unsigned long)(e.stamp / 1000u),   /* µs -> ms */
               (unsigned)e.level,
               (unsigned)e.code,
               (unsigned long)e.a,
               (unsigned long)e.b);
    }
}

/* ------------------------------------------------------------------ */
/* DiagnosisTask 的调试输出                                            */
/*                                                                     */
/* 这是**唯一的常规输出点**（见 FreeRTOSConfig 的打印约定）。            */
/*                                                                     */
/* 限流用"距上次打印超过 1 s"判断，而不是 "tick % 1000 < period" 这种   */
/* 取模写法：后者依赖 tick 恰好落在周期的整数倍上，而 vTaskDelayUntil    */
/* 的相位由启动时刻决定，换个启动时序就会变成每周期都打印或不打印。      */
/* ------------------------------------------------------------------ */

static void diag_tick(void)
{
    watchdog_service_diag_phase(AMR_WD_DIAG_LED,now_us());
    const amr_eth_stats_t *eth = amr_ethernetif_stats();
    TickType_t now = xTaskGetTickCount();
    uint32_t   log_sent = 0u;
    uint32_t   log_failed = 0u;
    uint8_t    di_mask = 0u;
    uint8_t    act_mask = 0u;
    unsigned   i;

    /* ------------------------------------------------------------------
     * 状态灯（板载 D7 蓝 / D8 红，见 docs/pin-map.md 6.1）
     *
     *   BLUE = 心跳，500ms 翻转一次 ⇒ 正常时约 1Hz 闪烁
     *          它由 DiagnosisTask 驱动，所以"灯不闪了"就等于
     *          "诊断任务没在跑" —— 这正是运行指示要的语义。
     *   RED  = 故障，锁存：有任务历史不健康，或安全表决未允许运动
     *
     * 心跳放在 1 秒限流**之前**：限流是为了省串口/网络的流量，
     * 不该把心跳也拖慢。
     *
     * 用"距上次翻转超过 500ms"而不是 tick 取模 —— 理由同下面的限流注释：
     * 取模依赖 tick 恰好落在周期的整数倍上，而相位由启动时刻决定。
     * ------------------------------------------------------------------ */
    if ((now - s_led_last_toggle) >= pdMS_TO_TICKS(500)) {
        s_led_last_toggle = now;
        (void)amr_status_led_toggle(AMR_LED_BLUE);
    }
    (void)amr_status_led_set(AMR_LED_RED,
                             (watchdog_service_unhealthy_count() > 0u) ||
                             !amr_safety_motion_enabled());

    /* 开关机按钮的长按检测。
       ⚠️ 必须**每拍**调用、放在 1 秒限流之前 —— 漏看一次"松开"就会
       让长按计时断掉（见 app/shutdown.h）。它内部用时刻差判断，
       所以这里的调用周期抖动不影响结果。 */
    watchdog_service_diag_phase(AMR_WD_DIAG_BUTTON,now_us());
    amr_shutdown_tick(amr_safety_channel_di(AMR_DI_IN12), (uint32_t)now);

    /* 事件日志：启动后满 3 秒 dump 一次，此后不再打。
       放在 1 秒限流之前 —— 它是一次性的，不该被限流吞掉。 */
    if (!s_log_dumped && (now >= pdMS_TO_TICKS(AMR_LOG_DUMP_DELAY_MS))) {
        s_log_dumped = true;
        watchdog_service_diag_phase(AMR_WD_DIAG_LOG_DUMP,now_us());
        log_dump();
    }
#if AMR_ENABLE_VELOCITY_TOPICS
    {
        watchdog_service_diag_phase(AMR_WD_DIAG_FAULT_LOG,now_us());
        static fault_bitmap_t last_faults;
        const fault_bitmap_t faults=amr_safety_faults();
        if(faults!=last_faults){printf("[fault] local_latches=%08lX\r\n",(unsigned long)faults);last_faults=faults;}
    }
    return; /* periodic numeric diagnostics now have one ROS publication owner */
#endif

    watchdog_service_diag_phase(AMR_WD_DIAG_TEXT,now_us());
    if ((now - s_diag_last_print) < pdMS_TO_TICKS(1000)) {
        return;
    }
    s_diag_last_print = now;

    amr_net_log_stats(&log_sent, &log_failed);

    /* ------------------------------------------------------------------
     * 安全状态摘要 —— 上板逐路验证 DI 通路的观测点
     *
     *   di  = 8 路 DI 去抖后的**"有信号"标志**（不是引脚电平！1 = 有信号），
     *         位序即 amr_di_ch_t 的顺序：
     *         bit0=IN00 bit1=IN01 bit2=IN02 bit3=IN03
     *         bit4=IN10 bit5=IN11 bit6=IN12 bit7=IN13
     *   act = 交给表决的输入，位序即 amr_safety_src_t：
     *         0=ESTOP 1=前防撞 2=后防撞 3=举升上限 4=举升下限 5/6=旋转限位
     *   mv  = 1 表示"允许运动"（急停/防撞未锁存）
     *
     * 空闲且接线正常时应该是 **di=00**（低有效 + 上拉为高 ⇒ 全部"无信号"）、
     * act=00、mv=1。把某路 INxx 短接到 GND（或压下对应开关）后，
     * di 与 act 的对应位应置 1（实测确认值，别按"引脚电平"去读）。
     * ------------------------------------------------------------------ */
    for (i = 0u; i < (unsigned)AMR_DI_COUNT; i++) {
        if (amr_safety_channel_di((amr_di_ch_t)i)) {
            di_mask |= (uint8_t)(1u << i);
        }
    }
    {
        const bool *act = amr_safety_channel_active();

        for (i = 0u; i < (unsigned)AMR_SSRC_COUNT; i++) {
            if (act[i]) {
                act_mask |= (uint8_t)(1u << i);
            }
        }
    }

    /* ------------------------------------------------------------------
     * heap 两列的含义 —— 这是**验证 11.1「运行期不碰堆」的观测点**：
     *
     *   heap = 当前空闲 / 历史最小空闲
     *
     *   LwIP 初始化会从 heap_4 取走一块（tcpip 线程栈、邮箱、信号量），
     *   所以启动后第一行就会看到 heap 小于 8192 —— 这是预期的。
     *
     *   关键是**看它会不会继续变小**：
     *     · 两列长期不变  -> 运行期没有动态分配，11.1 成立
     *     · min 持续下降  -> 有代码在运行期申请内存，必须揪出来
     *
     *   heap_4 本身是静态数组（不是 libc malloc），所以总量在链接期就固定；
     *   这里要防的是"碎片化把静态预算慢慢吃光"。
     * ------------------------------------------------------------------ */
    /* ------------------------------------------------------------------
     * logs 两列的含义 —— 验证"日志走没走网口"：
     *
     *   logs = 已发出的行数 / **改走串口回退**的行数
     *
     *   回退**不等于丢失**：发送失败时本模块会返回 false，调用方整段改走
     *   串口，所以那一行仍然出来了 —— 只是不在网口上。
     *
     *   ⚠️ 典型回退窗口是**上电早期**：网卡已 up、ARP 还没解析出对端 MAC，
     *      LwIP 待发队列溢出。**调启动问题时要把串口接上**，
     *      否则会以为"开机阶段什么都没发生"。
     *
     *   网络未就绪时的回退**不计入**这里（预期行为，不是异常）。
     * ------------------------------------------------------------------ */
    /* ------------------------------------------------------------------
     * bms 一列的含义 —— **电池「远程开关」保持回路的吸合耗时（ms）**。
     *
     * 电池只给 **2 秒**窗口：窗口内没人把回路保持住就整车下电
     * （见 docs/bms-protocol-notes.md §0）。这一列就是拿来看余量的：
     *
     *   0（或几十 ms）：吸合在上电最早期 —— **正常且最好**的结果
     *   ⚠️ 逼近 2000：启动慢到危险，随时可能整车上不了电，必须查启动路径
     *   **4294967295（UINT32_MAX）：根本没吸合** —— 多半是继电器/接线问题、
     *      代码路径没走到，或者正在跑旧固件（见 app/bms_hold.h）
     *
     * hold 一列：开关机按钮**当前已按住多少 ms**。按住时会一路涨到 3000，
     *             到 3000 就执行关机（整车下电、日志随即中断）。
     *             ⚠️ 看到它涨到接近 3000，说明有人正在关机，不是故障。
     * ------------------------------------------------------------------ */
    /* ------------------------------------------------------------------
     * can 几列的含义 —— 验证「CAN 物理层通不通」：
     *
     *   can = rx/tx/drop   （已入队的帧 / 已发出的帧 / 因缓冲满丢弃的帧）
     *   bo  = bus-off 累计次数
     *   hb  = 已见过 Heartbeat 的电机位图（依据 docs/can-protocol.md §2）：
     *           bit0 = node1 行走   bit1 = node2 行走
     *           bit2 = node3 举升   bit3 = node4 托盘旋转
     *
     * **只有 hb=F（1111）才是四台全通**；缺哪一位就查那一台的接线与 Node ID。
     *
     * hb 只增不减：它回答的是"这台电机露过面吗"，不是"它现在在线吗"。
     * node1/2（行走）静止时**完全沉默**，在线判定需要超时窗口 —— 那属于
     * `motor_device`（M4），见 can-protocol.md §5。
     *
     * ⚠️ **rx 恒为 0 而上电正常时，先查接线与终端电阻，再怀疑波特率** ——
     *    波特率错的表现是"总线完全静默，连错误帧都没有"（见 interfaces/can_bus.h）。
     * ------------------------------------------------------------------ */
    {
        amr_can_stats_t cs;
        unsigned        i;

        amr_can_bus_get_stats(&cs);

        printf("[amr] rx=%lu dmaerr=%lu tx=%lu | wd_bad=%lu | logs=%lu/%lu"
               " | di=%02X act=%02X mv=%u bms=%lu hold=%lu"
               " | can=%lu/%lu/%lu bo=%lu hb=%X"
               " | heap=%u/%u | %s\r\n",
               (unsigned long)eth->rx_frames,
               (unsigned long)eth->dma_errors,
               (unsigned long)eth->tx_frames,
               (unsigned long)watchdog_service_unhealthy_count(),
               (unsigned long)log_sent,
               (unsigned long)log_failed,
               (unsigned)di_mask,
               (unsigned)act_mask,
               (unsigned)(amr_safety_motion_enabled() ? 1u : 0u),
               (unsigned long)amr_bms_hold_delay_ms(),
               (unsigned long)amr_shutdown_held_ms(),
               (unsigned long)cs.rx_frames,
               (unsigned long)cs.tx_frames,
               (unsigned long)cs.rx_dropped,
               (unsigned long)cs.busoff,
               (unsigned)s_can_hb_mask,
               (unsigned)xPortGetFreeHeapSize(),
               (unsigned)xPortGetMinimumEverFreeHeapSize(),
               amr_tasks_stack_report());
        printf("[eth] rbu=%lu fatal=%lu rw=%lu txe=%lu hal=%lX dma=%lX sr=%lX at=%lu\r\n",
               (unsigned long)eth->rx_buffer_unavailable,(unsigned long)eth->fatal_bus_errors,
               (unsigned long)eth->rx_watchdog,(unsigned long)eth->tx_early,
               (unsigned long)eth->last_hal_error,(unsigned long)eth->last_dma_error,
               (unsigned long)eth->last_dma_status,(unsigned long)eth->last_error_ms);
#if AMR_ENABLE_VELOCITY_TOPICS
        {
            static amr_mechanism_fault_snapshot_t first;
            static bool reported;
            if(!reported && amr_mechanism_topics_fault_read(&first)){
                printf("[init-fault] at=%lu from=%lu why=%lu blk=%lX p=%lX di=%02X latch=%lX agent=%u charge=%u ma=%ld sw=%X/%X/%X/%X\r\n",
                    (unsigned long)first.stamp_us,(unsigned long)first.previous_init_state,
                    (unsigned long)first.init_reason,(unsigned long)first.startup_blocks,
                    (unsigned long)first.startup_permits,(unsigned)first.di_bits,
                    (unsigned long)first.safety_latches,(unsigned)first.agent_online,
                    (unsigned)first.charging_inhibit,(long)first.battery_current_ma,
                    (unsigned)first.motor_status_word[0],(unsigned)first.motor_status_word[1],
                    (unsigned)first.motor_status_word[2],(unsigned)first.motor_status_word[3]);
                reported=true;
            }
        }
#endif

        /* Preserve the rejection's original command/time across later zeros.
         * MicroRosTask owns the statistics; serialize this diagnostic copy. */
        {
            static uint32_t last_rejected;
            static amr_host_link_stats_t link;
            taskENTER_CRITICAL();
            amr_host_link_get_stats(&link);
            taskEXIT_CRITICAL();
            if (link.rejected != last_rejected) {
                const amr_host_motion_t *m = &link.last_reject_command;
                const bool age_valid = link.last_reject_epoch_ns > 0 && m->stamp_sec > 0 &&
                                       m->stamp_nanosec < 1000000000u;
                const int64_t age = age_valid ? (link.last_reject_epoch_ns -
                    (int64_t)m->stamp_sec * 1000000000LL - m->stamp_nanosec) / 1000LL : 0;
                const int32_t age_us = age > INT32_MAX ? INT32_MAX :
                                       (age < INT32_MIN ? INT32_MIN : (int32_t)age);
                printf("[host-reject] count=%lu rc=%d seq=%lu at=%lu age_valid=%u age_us=%ld ttl_ms=%lu\r\n",
                       (unsigned long)link.rejected, (int)link.last_reject_rc,
                       (unsigned long)m->seq, (unsigned long)link.last_reject_at,
                       (unsigned)age_valid, (long)age_us, (unsigned long)m->valid_for_ms);
                last_rejected = link.rejected;
            }
        }

        /* ------------------------------------------------------------------
         * CAN bring-up 观测（**临时行 —— bring-up 结束后应连同
         * can_bus.c 的 AMR_CAN_ACCEPT_ALL 一起删掉**）。
         *
         *   rx/drop/bo = 累计值（与主行一致，这里重复一次是为了方便单独截图）
         *   id: 03A*12 → 该 COB-ID 在**上一秒**内出现 12 次（打印后清零，
         *                所以显示的是"每秒频率"而不是累计）
         *   EMCY …     → 最近一条紧急报文的 COB-ID + 完整 8 字节载荷
         *
         * 为什么单开一行：主诊断行已经很长，而这一行是"临时放大镜"，
         * 它存在的唯一目的是**不依赖 CAN 分析仪就能看清总线上有谁**。
         *
         * ⚠️ **EMCY 的前两个字节是错误码（小端），第 3 字节是错误寄存器。**
         *    驱动器在报什么故障，答案就在这里 —— 2026-10-08 台架抓到
         *    `0x081~0x084` 共 16 帧，占当次抓包 31%，而原厂控制器在时
         *    `can-protocol.md` 记录的是"从未出现 EMCY"。
         * ------------------------------------------------------------------ */
        printf("[can] rx=%lu drop=%lu bo=%lu | id:",
               (unsigned long)cs.rx_frames,
               (unsigned long)cs.rx_dropped,
               (unsigned long)cs.busoff);

        for (i = 0u; i < AMR_CAN_HIST_SLOTS; i++) {
            if (s_can_hist[i].n > 0u) {
                printf(" %03lX*%lu",
                       (unsigned long)s_can_hist[i].id,
                       (unsigned long)s_can_hist[i].n);
                s_can_hist[i].n = 0u;   /* 打印即清零 ⇒ 下一秒重新统计 */
            }
        }

        if (s_can_emcy_seen) {
            printf(" | EMCY %03lX[%u]",
                   (unsigned long)s_can_emcy.id,
                   (unsigned)s_can_emcy.dlc);
            for (i = 0u; i < AMR_CAN_DLC_MAX; i++) {
                printf(" %02X", (unsigned)s_can_emcy.d[i]);
            }
        }

        /* 最近一帧 0x70x 的原始载荷 —— 用来判定"这四台发的是不是标准心跳"。 */
        if (s_can_hb_last_seen) {
            printf(" | hb_last %03lX[%u]",
                   (unsigned long)s_can_hb_last.id,
                   (unsigned)s_can_hb_last.dlc);
            for (i = 0u; i < AMR_CAN_DLC_MAX; i++) {
                printf(" %02X", (unsigned)s_can_hb_last.d[i]);
            }
        }

        /* NMT Start 的结果：pend=还没到发送时刻，ok=已入邮箱，FAIL=发不出去。
           它要和 hb_last 连起来看：**nmt=ok 之后 hb_last 若仍是 7F，
           说明驱动器收下了 NMT 却没动** —— 那才是真问题。 */
        printf(" | nmt=%s sy=%lu",
               (s_can_nmt_state == 1u) ? "ok" :
               ((s_can_nmt_state == 2u) ? "FAIL" : "pend"),
               (unsigned long)s_can_sync_count);

        printf("\r\n");

        /* ------------------------------------------------------------------
         * 正式电机栈 + 运动环：**一条线回答"轮子为什么不动"**。
         *
         *   [motor] L st=2 sw=5237 md=3 on=1 vf=0 f=0 | R … | RUN run=128 od=628 th=0
         *
         * ⚠️ 标签是 `[motor]` 而不是 `[mot]`：台架探针**早就有**一条 `[mot]` 行
         *    （格式完全不同），两者同名会让人不知道该看哪条。
         *         └ 每台：状态(0未启动/1序列中/2就绪/3故障) 状态字 实际模式
         *                 在线 回读不符次数 SDO失败次数
         *         └ 运动环：停止原因（RUN / NOCMD / SAFETY / MODE / DISABLED /
         *                   MOTOR / PARAM / TXBUSY）+ 已发指令数 + 里程计
         *
         * 判断口诀：**先看 `mot=`** —— 它是"没动"的根因；再看两台 `st=`。
         * 典型组合：
         *   st=2 + mot=NOCMD    ⇒ 电机就绪，是**没有命令**（上层没发）
         *   st=2 + mot=SAFETY   ⇒ 电机就绪，是**安全没放行**（看安全行）
         *   st=1 + mot=MOTOR    ⇒ 使能序列还没跑完 / 卡住（看 vf 与 f）
         *   st=3                ⇒ 该台报故障，去看 `[can]` 行的 EMCY 错误码
         * ------------------------------------------------------------------ */
        {
            amr_motor_status_t m;
            amr_motion_status_t mo;
            unsigned n;

            printf("[motor]");
            for (n = 0u; n < 2u; n++) {
                amr_motor_read_status((n == 0u) ? AMR_MOTOR_WALK_LEFT
                                                : AMR_MOTOR_WALK_RIGHT, &m);
                /* `pos` 与 `fb` 是 2026-10-08 加的：里程计两次异常跳变都出在
                   "位置基准"上，而原始位置不可见就一直只能反推。
                   `fb=0` ⇒ 这一侧**从没收到过反馈**（node1/2 静止时正常）。
                   `vel` 是 `0x606C` 实际速度 —— 与下面 `cmd`（我们发出的
                   RPDO3 值）**同量纲**（§6.1 实测 g = 1.0000）⇒
                   两者并排就能切开"是我们发错了"还是"驱动器限住了"。 */
                printf(" %s st=%u sw=%04X md=%d on=%u vf=%u f=%u pos=%ld fb=%u vel=%ld",
                       (n == 0u) ? "L" : "R",
                       (unsigned)m.state,
                       (unsigned)m.status_word,
                       (int)m.mode_actual,
                       (unsigned)(m.online ? 1u : 0u),
                       (unsigned)m.verify_fail,
                       (unsigned)m.sdo_fail,
                       (long)m.position_inc,
                       (unsigned)(m.fb_seen ? 1u : 0u),
                       (long)m.velocity);
            }
            amr_motion_read_status(&mo);
            printf(" | %s run=%lu od=%ld th=%ld cmd=%ld,%ld\r\n",
                   amr_motion_stop_name(mo.reason),
                   (unsigned long)mo.cmds,
                   (long)mo.odom_distance,
                   (long)mo.odom_theta,
                   (long)mo.drive[0],
                   (long)mo.drive[1]);
        }

        /* ------------------------------------------------------------------
         * 台架 OD 探针（**只读**：绝不写对象、绝不使能）——
         *   [od] n3 sw=0x00000637 mode=0x00000000 acc=0x0001077E …
         *
         * 目的很具体：node3/4 此前"未读"（can-protocol §6 第 5 项），
         * 而 §6.3.4 的教训是**驱动器里 `0x6083` 存 0 ⇒ 速度永远爬不起来**，
         * 且它属于**配置类**参数、与使能无关 ⇒ 只能读出来，猜不出来。
         *
         * `=!` 前缀表示**读失败**，后面是中止码：
         *   `=!00000001` 本层自造的超时（驱动器根本没答 —— 它可能不在总线上）
         *   `=!06010002` 驱动器答了"对象不存在"（CiA301 标准码）⇒ **能力问题**
         * 两者的处置完全不同，所以分开显示（分界见 canopen.h 的
         * `AMR_CO_SDO_ABORT_REMOTE_MIN`）。
         *
         * ⚠️ **bring-up 完成后把 `AMR_OD_PROBE` 改回 0** —— 它按 100 ms 一拍
         *    占用两次 SDO 往返，是纯诊断开销。
         * ------------------------------------------------------------------ */
/* ⚠️ 2026-10-08：**置 0**。它违反本工程的硬规矩 ——
   台架探针与正式栈**共用同一个 SDO 通道**（见 `AMR_MOTOR_AUTO_START` 的说明）。
   实测后果：两边互相吞掉对方的 `take_result()` ⇒ 探针一行不打印，
   而**正式栈的使能序列回读全部失败**（现场只表现为"电机不动"）。
   ⇒ 机构状态改用下面的 `[mech]` 行（读 `motor_device` 自己的状态）：
     同一批事实、**零额外总线流量**，且 `vf=`/`f=` 反映"序列认不认"，比探针更该看。
   需要再用这个探针时：只在 `AMR_MOTOR_AUTO_START == 0`（正式栈没接管）时启用。 */
#define AMR_OD_PROBE 0
#if (AMR_OD_PROBE == 1)
        {
            static const uint16_t k_od_idx[] = {
                0x6041u,   /* 状态字：能动吗                       */
                0x6061u,   /* 实际模式（0x6060 只是请求值）        */
                0x6083u,   /* ★ 梯形加速度 —— §6.3.4 的根因参数    */
                0x6084u,   /* ★ 梯形减速度 —— 决定停车有多急       */
                0x1602u,   /* ★ RPDO3 映射：收的是 0x60FF 还是 0x607A（位置模式）*/
                0x1A01u,   /* TPDO2 映射：确认与 node1/2 同构      */
                0x607Au    /* ★ 目标位置：存在 ⇒ 支持位置模式      */
            };
            static const uint8_t k_od_sub[] = { 0u, 0u, 0u, 0u, 1u, 1u, 0u };
            static const char *const k_od_name[] = {
                "sw", "mode", "acc", "dec", "rpdo3", "tpdo2", "pos"
            };
            enum { OD_OBJ = 7 };
            static uint8_t  od_step;
            static bool     od_done[2];
            static int32_t  od_val[2][OD_OBJ];
            static uint32_t od_take[2][OD_OBJ];
            static bool     od_ok[2][OD_OBJ];

            unsigned pi;
            unsigned pj;

            /* ① 收：上一拍发出的结果 */
            for (pi = 0u; pi < 2u; pi++) {
                const uint8_t node = (uint8_t)(3u + pi);
                const amr_canopen_sdo_state_t s = amr_canopen_sdo_state(node);

                if ((s == AMR_CO_SDO_DONE) || (s == AMR_CO_SDO_ERROR)) {
                    int32_t  v = 0;
                    uint32_t a = 0u;

                    if (amr_canopen_sdo_take_result(node, &v, NULL, &a) == AMR_OK) {
                        od_val[pi][od_step]  = v;
                        od_take[pi][od_step] = a;
                        od_ok[pi][od_step]   = (s == AMR_CO_SDO_DONE) && (a == 0u);
                        od_done[pi]          = true;
                    }
                }
            }

            /* ② 两侧都收齐 ⇒ 换下一项；走完一轮 ⇒ 打印 */
            if (od_done[0] && od_done[1]) {
                od_done[0] = false;
                od_done[1] = false;
                od_step++;

                if (od_step >= (uint8_t)OD_OBJ) {
                    od_step = 0u;
                    for (pi = 0u; pi < 2u; pi++) {
                        printf("[od] n%u", 3u + pi);
                        for (pj = 0u; pj < (unsigned)OD_OBJ; pj++) {
                            if (od_ok[pi][pj]) {
                                printf(" %s=0x%08lX", k_od_name[pj],
                                       (unsigned long)(uint32_t)od_val[pi][pj]);
                            } else {
                                printf(" %s=!%08lX", k_od_name[pj],
                                       (unsigned long)od_take[pi][pj]);
                            }
                        }
                        printf("\r\n");
                    }
                }
            }

            /* ③ 发本项（只在空闲时；SDO 层每节点只允许一个在途作业） */
            for (pi = 0u; pi < 2u; pi++) {
                const uint8_t node = (uint8_t)(3u + pi);

                if (amr_canopen_sdo_state(node) == AMR_CO_SDO_IDLE) {
                    (void)amr_canopen_sdo_read_u32(node, k_od_idx[od_step],
                                                   k_od_sub[od_step], now_us());
                }
            }
        }
#endif

        /* ------------------------------------------------------------------
         * 机构两台（node3/4）的电机状态 —— 与上面 `[motor]` 行**同源、同格式**。
         *
         *   [mech] LIFT st=2 sw=5637 md=3 on=1 vf=0 f=0 pos=0 fb=1 vel=0 | ROT …
         *
         * 字段含义与 `[motor]` 行完全一致，判断口诀也一样：
         *   `st=1` ⇒ 使能序列还在跑；`st=2 + md=3` ⇒ 已进 OP_EN ✓；
         *   `st=3` + `f>0` ⇒ 报故障（看 `[can]` 的 EMCY / 中止码）；
         *   `vf>0` ⇒ 有回读不符（模式/加速度写不进去，见 §6.3.4）。
         *
         * ⚠️ 为什么不用 SDO 探针：见文件上方 `AMR_OD_PROBE` 的说明 ——
         *    探针与正式栈共用 SDO 通道，会互相吞结果。
         * ------------------------------------------------------------------ */
        printf("[mech]");
        {
            unsigned n;

            for (n = 0u; n < 2u; n++) {
            amr_motor_status_t m;

            amr_motor_read_status((n == 0u) ? AMR_MOTOR_LIFT
                                            : AMR_MOTOR_ROTATE, &m);
            printf(" %s st=%u sw=%04X md=%d on=%u vf=%u f=%u pos=%ld fb=%u vel=%ld tgt=%ld",
                   (n == 0u) ? "LIFT" : "ROT",
                   (unsigned)m.state,
                   (unsigned)m.status_word,
                   (int)m.mode_actual,
                   (unsigned)(m.online ? 1u : 0u),
                   (unsigned)m.verify_fail,
                   (unsigned)m.sdo_fail,
                   (long)m.position_inc,
                   (unsigned)(m.fb_seen ? 1u : 0u),
                   (long)m.velocity,
                   (long)m.target_cmd);
            }
        }

        /* ⚠️ 2026-10-09 加的**决定性观测**：
             `REASON`  = mechanism_control **自己认为**处在哪个状态
                         （RUN = 它认为还在下发目标 ⇒ 那问题在"它没收到停止意图"；
                          NOCMD = 它认为已停 ⇒ 那问题在"0 没送到驱动器"）
             `drive`   = 它算出来要下发的值（0 才对）
             `rpdo3`/`fail` = CANopen 层**交给发送口**的 RPDO3 帧数与失败数
                         （rpdo3 不涨 ⇒ 帧根本没发出去；fail 涨 ⇒ 发送口在拒）
          这三组数字一起看，"命令层"与"总线层"谁没走通立刻分明。 */
        {
            amr_mech_status_t   ms;
            amr_canopen_stats_t cs;

            amr_motor_status_t  mst;
            static uint32_t     s_last_op_lost;

            amr_mech_read_status(&ms);
            amr_canopen_get_stats(&cs);
            amr_motor_read_status(AMR_MOTOR_LIFT, &mst);
            printf(" | MECH %s lift=%ld rot=%ld rpdo3=%lu fail=%lu"
                   " | op_lost=%lu\r\n",
                   amr_mech_stop_name(ms.reason),
                   (long)ms.drive[AMR_MECH_LIFT],
                   (long)ms.drive[AMR_MECH_ROTATE],
                   (unsigned long)cs.target_tx,
                   (unsigned long)cs.target_fail,
                   (unsigned long)mst.op_lost_n);
            {
                static amr_co_target_diag_t diag;
                static amr_can_tx_failure_t hal_failure;
                static uint32_t last_target_fail, last_hal_fail;
                static amr_can_stats_t gate_stats;
                static uint32_t last_deferred;
                amr_can_bus_get_stats(&gate_stats);
                if (gate_stats.tx_deferred != last_deferred) {
                    printf("[can-txgate] deferred=%lu hal_fail=%lu\r\n",
                           (unsigned long)gate_stats.tx_deferred,
                           (unsigned long)gate_stats.tx_failed);
                    last_deferred = gate_stats.tx_deferred;
                }
                amr_canopen_get_target_diag(&diag);
                if (diag.total != last_target_fail) {
                    const uint32_t delta = diag.total - last_target_fail;
                    if (delta > AMR_CO_TARGET_FAIL_HISTORY) {
                        printf("[rpdo-gap] missed=%lu\r\n",
                               (unsigned long)(delta - AMR_CO_TARGET_FAIL_HISTORY));
                    }
                    for (unsigned j = 0u; j < AMR_CO_TARGET_FAIL_HISTORY; ++j) {
                        const unsigned start = (diag.total < AMR_CO_TARGET_FAIL_HISTORY)
                            ? 0u : diag.total % AMR_CO_TARGET_FAIL_HISTORY;
                        const amr_co_target_failure_t *event =
                            &diag.history[(start + j) % AMR_CO_TARGET_FAIL_HISTORY];
                        if ((event->node != 0u) && ((int32_t)(event->seq - last_target_fail) > 0)) {
                            printf("[rpdo-fail] seq=%lu n=%u rc=%d v=%ld us=%lu tv=%u df=%u\r\n",
                                (unsigned long)event->seq, (unsigned)event->node, (int)event->rc,
                                (long)event->value, (unsigned long)event->stamp,
                                (unsigned)event->stamp_valid, (unsigned)event->deferred);
                        }
                    }
                    printf("[rpdo-fails] n1=%lu n2=%lu n3=%lu n4=%lu busy=%lu other=%lu\r\n",
                        (unsigned long)diag.by_node[0], (unsigned long)diag.by_node[1],
                        (unsigned long)diag.by_node[2], (unsigned long)diag.by_node[3],
                        (unsigned long)diag.busy, (unsigned long)diag.other);
                    last_target_fail = diag.total;
                }
                amr_can_bus_get_tx_failure(&hal_failure);
                if (hal_failure.seq != last_hal_fail) {
                    printf("[can-txfail] seq=%lu id=%lx hal=%lu err=%lx free=%lu tsr=%lx esr=%lx\r\n",
                        (unsigned long)hal_failure.seq, (unsigned long)hal_failure.id,
                        (unsigned long)hal_failure.hal_status, (unsigned long)hal_failure.error_code,
                        (unsigned long)hal_failure.free_mailboxes, (unsigned long)hal_failure.tsr,
                        (unsigned long)hal_failure.esr);
                    last_hal_fail = hal_failure.seq;
                }
            }
            /* ★ 掉使能证据：只在 `op_lost_n` 变化（又掉一次）时**单独打一行**，
                 免得塞进 [mech] 行被 256B 日志缓冲截断。字段：
                 err=0x603F 错误码 / di=0x60FD 数字输入 / din=DIN1~5 功能
                 ctrl=0x6040 控制字（0x0006=有 Shutdown 写） / stopsh=stop_verify 撤使能次数 */
            if (mst.op_lost_n != s_last_op_lost) {
                s_last_op_lost = mst.op_lost_n;
                printf("[op-lost] n3 n=%lu err=0x%04X di=0x%08lX"
                       " din=0x%04X/0x%04X/0x%04X/0x%04X/0x%04X"
                       " ctrl=0x%04X stopsh=%lu\r\n",
                       (unsigned long)mst.op_lost_n,
                       (unsigned)mst.err_code,
                       (unsigned long)mst.digital_in,
                       (unsigned)mst.din_func[0],
                       (unsigned)mst.din_func[1],
                       (unsigned)mst.din_func[2],
                       (unsigned)mst.din_func[3],
                       (unsigned)mst.din_func[4],
                       (unsigned)mst.ctrl_word,
                       (unsigned long)mst.stop_shutdown_n);
            }
        }

        /* ------------------------------------------------------------------
         * TPDO2 反馈（**同为临时 bring-up 行**）。
         *
         *   n3 p=8191.930rev v=0.015rpm
         *      ↑ 实际位置（§6.1：65536 inc/转）  ↑ 实际速度（17476.3/每 rpm）
         *
         * ⚠️ 只显示**本秒内真的收到过**的节点（和上面 `id:` 一样打印即清）——
         *    否则会拿陈旧值冒充在线。node1/2 静止时本来就沉默（§5）。
         *
         * ⚠️ 位置是**电机轴 inc**，不含减速比（§6.1）；机械侧换算要另乘。
         * ------------------------------------------------------------------ */
        printf("[tpd2]");
        for (i = 0u; i < AMR_CAN_TPD2_NODES; i++) {
            if (s_can_tpd2[i].seen) {
                printf(" n%u p=", i + 1u);
                print_milli(inc_to_mrev(s_can_tpd2[i].pos_inc), "rev");
                /* 同时打出原始字段：一旦"换算看着不对"，能立刻分清是
                   标度问题还是驱动器真的报了 0 —— 省一轮瞎猜。 */
                printf("(0x%08lX) v=",
                       (unsigned long)(uint32_t)s_can_tpd2[i].pos_inc);
                print_milli(raw_to_mrpm(s_can_tpd2[i].spd_raw), "rpm");
                printf("(0x%08lX)",
                       (unsigned long)(uint32_t)s_can_tpd2[i].spd_raw);
                s_can_tpd2[i].seen = false;   /* 打印即清 ⇒ 下一秒重新统计 */
            }
        }
        printf("\r\n");

        /* ------------------------------------------------------------------
         * SDO 脚本结果（**临时 bring-up 行**）。
         *
         *   [sdo] step=14/14 | n1 sw=0x4231(EN) mode=3 tgt=0 | n2 …
         *   [sdo] wr: n1/6060=OK n1/6040=OK n2/6060=OK n2/6040=OK | gate=ok
         *
         * 判断口诀：
         *   **FAULT** ⇒ 驱动器报故障，去看 `[can]` 行的 EMCY 错误码
         *   **EN**     ⇒ 使能位起来了（这才是"使能成功"）
         *   **mode**   ⇒ 必须是 **3 或 -3（速度模式）**：`-4` 是脉冲模式，
         *                那种模式下 `0x60FF` 会被忽略
         *   **tgt**    ⇒ 必须是 **0**：非零的话一使能轮子就转
         *
         * 写的结果三态：
         *   **OK**           写入被驱动器接受
         *   **ABORT(0x…)**   被拒，括号里是中止码（现场证据，别丢）
         *   **BLOCK**        被写闸挡住，**根本没发出去**
         *
         * ⚠️ 只显示**收到过响应**的项；`step=已发/总共` 不一致 = 脚本没走完。
         * ------------------------------------------------------------------ */
        printf("[sdo] step=%u/%u await=%d vel=n%u", s_can_sdo_done,
               (unsigned)AMR_SDO_SCRIPT_LEN, s_can_sdo_await,
               (unsigned)s_sdo_vel_node);

        for (i = 0u; i < 2u; i++) {                 /* 只关心两台行走 */
            const uint8_t node = (uint8_t)(i + 1u);
            uint32_t sw = 0u, mode = 0u, tgt = 0u;
            uint8_t  mode_sz = 0u, tgt_sz = 0u;

            if (!sdo_val_get(node, AMR_CAN_IDX_STATUSWORD, &sw, NULL)) {
                continue;
            }

            (void)sdo_val_get(node, AMR_CAN_IDX_MODE, &mode, &mode_sz);
            (void)sdo_val_get(node, AMR_CAN_IDX_TGT_VEL, &tgt, &tgt_sz);

            printf(" n%u sw=", (unsigned)node);
            print_sw((uint16_t)sw);
            printf(" mode=%ld tgt=%ld",
                   sdo_signed(mode, mode_sz), sdo_signed(tgt, tgt_sz));
        }
        printf("\r\n");

        /* ------------------------------------------------------------------
         * node1 的"现场"读数（**临时 bring-up 行**）。
         *
         *   [n1 ] am=3 av=17476.3rpm pos=0.000rev cur=0 pol=0
         *
         * 判断口诀：
         *   **am**（实际模式，`0x6061`）⇒ **必须是 3**。若是 `-4`，说明改模式
         *        只停在"请求"上、没真生效 ⇒ `0x60FF` 会被忽略、轮子不动。
         *   **av**（实际速度）⇒ 是否真在转。
         *   **cur**（实际电流 `0x6078`）⇒ **分两种"不动"**：
         *        ≈0 ⇒ 驱动器没在使劲（指令/模式问题）
         *        ≠0 ⇒ 在使劲却没动（机械卡住 / 力矩上限）
         *   **pol**（运行极性 `0x607E`）⇒ 转向符号约定。
         * ------------------------------------------------------------------ */
        /* ------------------------------------------------------------------
         * OD 探测结果（**临时 bring-up 行**）：PDO 映射读出来是什么。
         *
         * 映射项解码：`obj=0x1602/s0/32b` 这种读法 ——
         *   `obj` = 被映射的对象索引、`s` = 它的子索引、`32b` = 位长。
         * 子索引 0 的那项是**条目数**（打印成整数）。
         *
         * 这一行要回答的问题很具体：**速度设定值到底装进哪个对象**。
         * 如果是 `0x60FF` 就与我们已写的通道一致；如果是别的（`0x6042` 之类），
         * 那么"写 0x60FF 没反应"就完全解释得通。
         * ------------------------------------------------------------------ */
        if (!s_od_probe_done) {
            unsigned k;

            printf("[od]");

            for (k = 0u; k < AMR_OD_PROBE_COUNT; k++) {
                /* ⚠️ 到第 13 项换个行：一行 18 个字段会被串口工具/日志截掉，
                   **诊断信息长了就等于没有**（本项目反复栽在这上面）。 */
                if (k == AMR_OD_PROBE_SPLIT) {
                    printf("\r\n[odp]");
                }

                printf(" %s=", s_od_probe[k].label);

                if (!s_od_probe_val[k].got) {
                    printf("--");
                } else if (s_od_probe_val[k].abort != 0u) {
                    printf("ABORT(0x%08lX)",
                           (unsigned long)s_od_probe_val[k].abort);
                } else if (s_od_probe[k].sub == 0u) {
                    printf("%lu", (unsigned long)s_od_probe_val[k].raw);
                } else {
                    const uint32_t v = s_od_probe_val[k].raw;

                    printf("obj=0x%04lX/s%lu/%lub",
                           (unsigned long)((v >> 16) & 0xFFFFu),
                           (unsigned long)((v >> 8) & 0xFFu),
                           (unsigned long)(v & 0xFFu));
                }
            }
            printf("\r\n");
        }

        /* 两台并排打 —— 本轮实验的关键就是**同时**看到两台。
           只报 `sw`/`av`/`pos` 三个：状态字判"使能了没有"，速度与位置判"动了没有"。 */
        {
            unsigned n;

            for (n = 1u; n <= 2u; n++) {
                if (n > 1u) {
                    printf(" | ");
                } else {
                    printf("[mot] ");
                }

                printf("n%u ", n);
                print_sdo_obj((uint8_t)n, AMR_CAN_IDX_STATUSWORD, "sw");
                printf(" ");
                print_sdo_obj((uint8_t)n, AMR_CAN_IDX_VEL_ACTUAL, "av");
                printf(" ");
                print_sdo_obj((uint8_t)n, AMR_CAN_IDX_POS, "pos");
            }
            printf("\r\n");
        }

        /* ------------------------------------------------------------------
         * 短汇总（**临时 bring-up 行**）—— 一行说清"脚本走完没有、有没有被挡、
         * 几帧 RPDO3 发出去了"。
         *
         * ⚠️ 加它的理由很实际：`[sdo] wr:` 那行有两百多字符，串口工具和日志
         *    检索都容易只看到半行 —— **诊断信息长了就等于没有**（本项目已经
         *    在这上面栽过好几次：`gate=ok` 覆盖掉每步原因、`[od]` 整体错位）。
         *    ⇒ 常态只留这一行；详细的 `[sdo] wr:` **只在真出事时才打**。
         * ------------------------------------------------------------------ */
        {
            unsigned k;
            unsigned blocked = 0u;
            unsigned timeout = 0u;
            unsigned aborted = 0u;

            for (k = 0u; k < AMR_SDO_SCRIPT_LEN; k++) {
                const int slot = sdo_slot_get(s_sdo_script[k].node,
                                              s_sdo_script[k].index);

                if (s_sdo_result[k] == AMR_SDO_RES_BLOCKED) { blocked++; }
                if (s_sdo_result[k] == AMR_SDO_RES_TIMEOUT) { timeout++; }
                if ((slot >= 0) && (s_sdo_val[slot].abort != 0u)) { aborted++; }
            }

            /* ------------------------------------------------------------------
         * 启动自检：**脚本里的节点号只允许是 `AMR_DEBUG_NODE` 或 `0`（等待步）**。
         *
         * ⚠️ 这条自检是被实测逼出来的，代价不小：节点号散在二十多行里，换台时
         *    漏改一行**不会报错**，只会表现为"**某台根本没被使能**、状态字停在
         *    `0x4231`" —— 现场极难往"漏改了一行"上想。
         *    ⇒ **让漏改在启动时就喊出来**，而不是让人从现象倒推。
         * ------------------------------------------------------------------ */
        {
            unsigned k;
            bool     mismatched = false;

            for (k = 0u; k < AMR_SDO_SCRIPT_LEN; k++) {
                /* 本轮（两台同时实验）里 node1/node2 都是**有意为之**，故两个都放行。
                   ⚠️ 这条自检的价值是"挡住来路不明的节点号"，不是"只准一台"。 */
                if ((s_sdo_script[k].node != 0u) &&
                    (s_sdo_script[k].node != 1u) &&
                    (s_sdo_script[k].node != 2u)) {
                    mismatched = true;
                }
            }

            if (mismatched) {
                printf("[cfg] !! 脚本里有步骤的节点号 != AMR_DEBUG_NODE\r\n");
            }
        }

        printf("[sum] step=%u/%u blk=%u tmo=%u abo=%u vel=n%u mp=",
                   s_can_sdo_done, (unsigned)AMR_SDO_SCRIPT_LEN,
                   blocked, timeout, aborted, (unsigned)s_sdo_vel_node);

            for (k = 0u; k < AMR_SDO_SCRIPT_LEN; k++) {
                if (s_sdo_script[k].op != AMR_SDO_OP_RPDO3) {
                    continue;
                }
                printf("%s%ld",
                       (s_sdo_result[k] == AMR_SDO_RES_SENT) ? "S" : "B",
                       sdo_signed(s_sdo_script[k].value, 4u));
            }
            printf("\r\n");
        }

        printf("[wr-bad]");

        {
            unsigned k;

            for (k = 0u; k < AMR_SDO_SCRIPT_LEN; k++) {
                const int slot = sdo_slot_get(s_sdo_script[k].node,
                                              s_sdo_script[k].index);

                if ((s_sdo_script[k].op != AMR_SDO_OP_DN) &&
                    (s_sdo_script[k].op != AMR_SDO_OP_RPDO3)) {
                    continue;
                }

                /* ⚠️ **只报异常**：全 OK 时这一行基本是空的。
                   理由与 `[sum]` 一样 —— 诊断行一长就没人看得住，长的等于没有。 */
                if ((s_sdo_result[k] == AMR_SDO_RES_NONE) ||
                    (s_sdo_result[k] == AMR_SDO_RES_SENT)) {
                    const bool ok_dn = (slot >= 0) && s_sdo_val[slot].acked &&
                                       (s_sdo_val[slot].abort == 0u);

                    if ((s_sdo_script[k].op == AMR_SDO_OP_RPDO3) || ok_dn) {
                        continue;
                    }
                }

                /* `p` = 走 RPDO3 发出去的（没有响应可等，发出即算） */
                printf(" #%u n%u/%04X%s(v=%ld)=", k,
                       (unsigned)s_sdo_script[k].node,
                       (unsigned)s_sdo_script[k].index,
                       (s_sdo_script[k].op == AMR_SDO_OP_RPDO3) ? "p" : "",
                       sdo_signed(s_sdo_script[k].value, 4u));

                if (s_sdo_result[k] == AMR_SDO_RES_BLOCKED) {
                    printf("BLOCK(%s", s_sdo_gate[k].reason);

                    /* 把闸当时看到的三个值一并打出来 —— 光有原因不够，
                       要能对得上"当时到底读到了什么"。 */
                    if (s_sdo_gate[k].have) {
                        printf(",n%u sw=0x%04lX md=%ld tgt=%ld",
                               (unsigned)s_sdo_gate[k].node,
                               (unsigned long)s_sdo_gate[k].sw,
                               sdo_signed(s_sdo_gate[k].mode, 1u),
                               sdo_signed(s_sdo_gate[k].tgt, 4u));
                    }
                    printf(")");
                } else if (s_sdo_result[k] == AMR_SDO_RES_TIMEOUT) {
                    printf("TIMEOUT");
                } else if (s_sdo_result[k] != AMR_SDO_RES_SENT) {
                    printf("pending");
                } else if (s_sdo_script[k].op == AMR_SDO_OP_RPDO3) {
                    printf("SENT");                  /* PDO 没有响应可等 */
                } else if ((slot >= 0) && (s_sdo_val[slot].abort != 0u)) {
                    printf("ABORT(0x%08lX)", (unsigned long)s_sdo_val[slot].abort);
                } else if ((slot >= 0) && s_sdo_val[slot].acked) {
                    printf("OK");
                } else {
                    printf("no-rsp");
                }
            }
        }

        printf("\r\n");
    }
}

/* ------------------------------------------------------------------ */
/* 安全脊柱的一拍                                                      */
/*                                                                     */
/* 顺序即安全要求：读电平 → 归一化+消抖 → 表决，**在本周期内立刻生效**， */
/* 不经任何队列、事件或快照。这是指南 5.1 要点 3 说的"安全脊柱不依赖     */
/* 软件栈"—— 它不读命令快照、不等别的任务，因此 L1~L6 卡死也照样成立。  */
/*                                                                     */
/* 放在 SafetyTask（1ms，最高优先级）里跑；消抖参数按 1ms 采样周期标定，  */
/* 见 safety_channel.h 的 AMR_DI_NEED_SAMPLES。                         */
/* ------------------------------------------------------------------ */

static void safety_tick(void)
{
    uint8_t raw = 0u;
    uint16_t di_bits = 0u, do_bits = 0u;
    unsigned channel;
    const bool input_ok = amr_safety_io_read(&raw) == AMR_OK;

    if (!input_ok) {
        /* 读 GPIO 失败（理论上不该发生）时按"最不安全"处理：喂**全 1**。
           ⚠️ 2026-09-30 修正：此处原为全 0，理由"8 路 DI 全部低有效"。该前提已不成立 ——
              急停与开关机是**常闭**回路（高有效），喂全 0 意味着"回路闭合 = 未急停"，
              正好把急停放行了，是**失效危险**方向。
              喂全 1 则：常开类（限位/防撞条）判"有信号"，常闭类（急停）也判"有信号"
              ⇒ **两类都进失效安全侧**，宁可挡住不让动。
           这条由 test_safety_channel.c 的极性断言配套保护。 */
        raw = 0xFFu;
    }

    (void)amr_safety_channel_step(raw);

    /* 表决输入直接取通道模块的输出，中间不做任何加工 —— 加工点越多，
       安全逻辑越难核对。 */
    (void)amr_safety_update(amr_safety_channel_active());
    amr_bms_motion_guard_update(now_us());

    /* ---- 只记"变化"，不记"状态" ----
       安全状态是持续量，每毫秒记一次会把环形缓冲冲垮，真正关键的那条
       （第一次触发）反而被挤掉。所以只在**故障位发生增删**时记一条。

       记录本身不是为了实时反应（那是表决的职责），而是为了**事后说清
       什么时候触发了什么** —— 二级/三级监督的输入。 */
    {
        static fault_bitmap_t s_prev_faults;
        const fault_bitmap_t  now_faults = amr_safety_faults();
        const fault_bitmap_t  appeared   = now_faults & ~s_prev_faults;
        const fault_bitmap_t  vanished   = s_prev_faults & ~now_faults;

        if (appeared != FAULT_BIT_NONE) {
            amr_log_write(now_us(), AMR_LOG_ERROR, AMR_LOG_EV_SAFETY_TRIP,
                          (uint32_t)appeared, (uint32_t)now_faults);
        }
        if (vanished != FAULT_BIT_NONE) {
            amr_log_write(now_us(), AMR_LOG_WARN, AMR_LOG_EV_SAFETY_CLEAR,
                          (uint32_t)vanished, 0u);
        }
        /* ---- 安全灯光：锁存边沿驱动 SAFETY 层（急停/防撞 → 红闪）----
           灯光本身不是安全动作，但它是"危险事件"的视觉警示。这里**不在
           DmxTask 里读安全状态**（那样 DmxTask 就要依赖 L4 安全，分层越界），
           而是由安全侧在锁存变化时主动 submit/clear SAFETY 场景，DmxTask
           只管渲染 `amr_dmx_active_scene` 取到的最高优先级层 —— 优先级分层
           保持单向、不反向依赖。

           触发用边沿、不用电平：锁存期间不重复 submit（场景不变），
           清除瞬间 clear 一次即可，自动回退到主控下发的 NORMAL/CHARGING 场景。

           颜色/灯效对齐手册 kFault 默认：红色闪烁，频率 2 Hz（手册推荐
           "一般闪烁 1~2"）。 */
        if ((s_prev_faults == FAULT_BIT_NONE) && (now_faults != FAULT_BIT_NONE)) {
            amr_dmx_scene_t scene;
            amr_dmx_scene_set_all(&scene, 255u, 0u, 0u, AMR_DMX_MODE_BLINK, 2u);
            (void)amr_dmx_submit(AMR_DMX_PRIO_SAFETY, &scene);
        } else if ((s_prev_faults != FAULT_BIT_NONE) && (now_faults == FAULT_BIT_NONE)) {
            (void)amr_dmx_clear(AMR_DMX_PRIO_SAFETY);
        }

        s_prev_faults = now_faults;
    }

    /* 本地保护先完成，再写只读上行快照；发布端不参与安全表决。 */
    {
        static state_safety_t snapshot;
        const bool output_ok = amr_safety_io_read_outputs(&do_bits) == AMR_OK;
        for (channel = 0u; channel < (unsigned)AMR_DI_COUNT; ++channel) {
            if (amr_safety_channel_di((amr_di_ch_t)channel)) {
                di_bits |= (uint16_t)(1u << channel);
            }
        }
        amr_safety_status_capture(di_bits, do_bits, input_ok && output_ok, now_us(), &snapshot);
        state_snapshot_set_safety(&snapshot);
    }
}

/* ------------------------------------------------------------------ */
/* 各任务的周期工作                                                    */
/*                                                                     */
/* 骨架阶段绝大多数是空的。这里刻意把"将来要填什么"列出来，             */
/* 让后续工作有明确落点，也避免后来者以为这些空函数是遗留垃圾。         */
/*                                                                     */
/* ⚠️ 写 TODO 时**写"缺什么、为什么"，别写"哪个阶段做"** —— 阶段号会随  */
/*    计划变动而腐烂，本文件就有过先例（见 463 行的更正记录）。          */
/* ------------------------------------------------------------------ */

static void task_tick(const amr_task_desc_t *d)
{
#if defined(AMR_LIGHT_BENCH) && AMR_LIGHT_BENCH
    /* 灯光实验不推进电机使能/控制或机构台架；保留安全采集和本地安全灯效。 */
    if (d->id == AMR_WD_CANOPEN || d->id == AMR_WD_MOTION || d->id == AMR_WD_MECHANISM) { return; }
#endif
    switch (d->id) {
        case AMR_WD_DIAG:
            diag_tick();
#if !AMR_ENABLE_VELOCITY_TOPICS
            /* ROS profiles already publish numeric status in one place.
             * Keep diag_tick's LED/button/fault handling, but do not re-add
             * synchronous periodic UART output after its ROS early return. */
#if defined(AMR_ENABLE_STARTUP_SUPERVISOR) && AMR_ENABLE_STARTUP_SUPERVISOR
            {
                static amr_startup_status_t startup;
                static amr_time_us_t last_startup_log;
                const amr_time_us_t now=now_us();
                if(amr_time_diff(now,last_startup_log)>=1000000u){
                    last_startup_log=now;amr_startup_read(&startup);
                    printf("[startup] st=%u blk=%lx p=%lx low=%u reset=%u/%lu/%lu key=%u ro=%u\r\n",
                        (unsigned)startup.decision.state,(unsigned long)startup.decision.blocks,
                        (unsigned long)startup.decision.permits,(unsigned)startup.decision.low_battery_report,
                        (unsigned)startup.last_reset_result,(unsigned long)startup.reset_accepted,
                        (unsigned long)startup.reset_rejected,(unsigned)startup.in03_enabled,
                        (unsigned)startup.readonly);
                }
            }
#endif
            /* 灯带 DMX512 诊断打印。
               ⚠️ **必须在这里打，不能在 DmxTask 里打** —— DmxTask 栈只有 1 KB，
               printf 的固定开销就数百字节 ⇒ 溢出即复位（2026-10-10 首版实测）。
               本任务 2 KB，且本就是"日志与诊断"的归属（见 task_table.h 注释）。 */
            {
                static state_snapshot_t s_snap;
                static uint8_t           s_dmx_mapped = 0u;

                state_snapshot_read(&s_snap);

                /* ① 首次打一次完整映射表：物理位置 → 起始通道。
                   现场核对这张表与肉眼所见是否一致即可。 */
                if (s_dmx_mapped == 0u) {
                    amr_dmx_cfg_t c;

                    amr_dmx_default_cfg(&c);      /* 纯函数，与 DmxTask 同一份事实 */
                    s_dmx_mapped = 1u;
                    printf("[dmx] 实测映射 左前=%u 右前=%u 左后=%u 右后=%u"
                           " | 槽位 G,R,B,W | 应显示 左前红 右前绿 左后蓝 右后白\r\n",
                           (unsigned)c.start_ch[AMR_DMX_LAMP_LF],
                           (unsigned)c.start_ch[AMR_DMX_LAMP_RF],
                           (unsigned)c.start_ch[AMR_DMX_LAMP_LR],
                           (unsigned)c.start_ch[AMR_DMX_LAMP_RR]);
                }

                /* ② 常态心跳，1 Hz 一行，确认板子没重启（f 应匀速 +50/秒） */
                {
                    static amr_time_us_t s_dmx_log_at;

                    if (amr_time_diff(now_us(), s_dmx_log_at) >= 1000000u) {
                        s_dmx_log_at = now_us();
                        printf("[dmx] f=%lu e=%lu len=%u max=%u de=%d hal=%lu dt=%lu\r\n",
                               (unsigned long)s_snap.dmx.frames,
                               (unsigned long)s_snap.dmx.errors,
                               (unsigned)s_snap.dmx.len,
                               (unsigned)s_snap.dmx.ch_max,
                               s_snap.dmx.de ? 1 : 0,
                               (unsigned long)s_snap.dmx.last_hal_error,
                               (unsigned long)s_snap.dmx.last_error_ms);
                    }
                }
            }
            /* TODO(storage): **掉电保护** —— log_service 的环形缓冲与事件记录
               已完成（services/log/），剩"落盘"这一段，要等 storage_service
               （EEPROM + W25Q128）。
               2026-09-30 更正：此处原为「TODO(P5): 环形缓冲、事件记录、掉电保护」，
               前两项其实早就做完了，标记却没销 —— 典型的"阶段号掩盖真实状态"。 */
#endif
            break;

        case AMR_WD_SAFETY:
            /* 安全脊柱：读 DI → 归一化+消抖 → 表决。见 safety_tick()。
               TODO(safety-do): 按表决结果驱动安全 DO（切断/使能）。
               ⚠️ **范围待重新界定**：原有措辞是"需先确定各 DO 通道的用途"，
                  但 2026-09-30 已确认**急停由电机驱动器自带功能硬切动力、
                  不经 MCU**（见 docs/pin-map.md 7.7）。于是"MCU 到底要不要
                  输出切断信号"这件事本身变小了 —— 重新划范围之前，
                  不要照旧把它当成一大块工作。 */
            safety_tick();
            break;

        case AMR_WD_CANOPEN:
            /* 目前只做出队与心跳计数（见 canopen_tick）。
               TODO(canopen): canopen_stack —— NMT / Heartbeat / EMCY / SDO / PDO
                              ⇒ 里程碑 M3（CANopen 与单电机） */
            canopen_tick();
            break;

        case AMR_WD_MOTION:
            /* 运动环（L4）：命令快照 → 差速解算 → 两台 RPDO3。
               ⚠️ 它**不自己推里程计** —— 那由 CANopen 任务按反馈节拍做
                  （见 amr_motion_update_odom 的说明），这里只跑 5 ms 控制环。
               ⚠️ 电机没进 READY 时本环只发"停车 0"，不会报错刷屏 ——
                  原因记在 [mot] 行的 `mot=` 字段里。 */
            amr_motion_update(now_us());
            {
                static amr_motor_status_t left_feedback, right_feedback;
                static amr_chassis_params_t params;
                static state_drive_velocity_t velocity;
                taskENTER_CRITICAL();
                amr_motor_read_status(AMR_MOTOR_WALK_LEFT, &left_feedback);
                amr_motor_read_status(AMR_MOTOR_WALK_RIGHT, &right_feedback);
                amr_chassis_get_params(&params);
                taskEXIT_CRITICAL();
                amr_drive_status_capture(&left_feedback, &right_feedback, &params,
                                          now_us(), &velocity);
                state_snapshot_set_velocity(&velocity);
#if defined(AMR_ENABLE_WHEEL_TRACE) && AMR_ENABLE_WHEEL_TRACE
                amr_wheel_trace_tick(now_us(), &left_feedback, &right_feedback, &velocity);
                amr_stop_timing_tick(now_us(), &velocity);
#endif
            }
            break;

        case AMR_WD_MECHANISM:
#if (AMR_BENCH_CLEAR_ESTOP == 1)
            /* 台架专用：上电后自动清一次急停锁存（两道约束见宏定义处）。
               真机路径是主控下发 CMD_RESET_FAULT —— 那时本段必须删掉。 */
            {
                static bool s_estop_cleared;

                if (!s_estop_cleared && (now_us() > 3000000u) &&
                    !amr_safety_src_active(AMR_SSRC_ESTOP)) {
                    s_estop_cleared = true;
                    (void)amr_safety_clear(FAULT_BIT_ESTOP);
                }
            }
#endif

            /* ⚠️ 传 NULL 表示「没有命令」：给 `cmd_snapshot` 加第二路命令会牵动它与
               ESTOP 共享的 `validity` 语义（那是有测试保护的模块），另行评审。
               ⇒ 未开台架时本模块只会报 PARAM（参数未实测），**这是正确行为**：
                 它如实说明"链路还没具备条件"，而不是含糊地"机构不动"。
               TODO(mechanism): 位置闭环与回零（缺行程与回零方向，见指南 15 章）
                               ⇒ 里程碑 M4 */
/* ★ 边沿法标定（限位两次触发之间 = 一整圈）：0 = 关。
   ⚠️⚠️ **必须定义在 `#if` 之前** —— 原定义在本块**之后**（3599 行）⇒ 预处理时尚未定义
   ⇒ 未定义标识符按 0 ⇒ **整块被静默剔除，且没有任何警告** ✗
   （2026-10-09 实测：改了这里的代码却"完全没效果"、总线上连新打印都没有，就是这个原因）。
   它比"转到我们以为的 N 度"可靠：**不需要人读角度**，误差只剩限位的重复精度。 */
#define AMR_MECH_BENCH_EDGE      0     /* 旋转标度已实测完毕（178.06 ✓）⇒ 暂时关闭 ✓ */
#define AMR_MECH_BENCH_LIFT      0     /* ★ 2026-10-10 关 ⇒ **上电不再自动往复** ✓
                                          举升标定早已完成（span 892,347 inc / 5.36 mm
                                          每驱动轴转），掉使能也已定位并修复 ✓
                                          （根因 = -480000 处限位 DI 抖动被 stop_verify
                                          放大，已在 amr_motor_set_target 里修掉）。
                                          现在台架专注灯带调试，机构保持静止 ✓
                                          重开只需改回 1 ✓（实现见 AMR_WD_MECHANISM）。 */
#define AMR_MECH_BENCH_LIFT_MM_S 5     /* 举升台架速度：**慢**（有重力 ✗，别快） */
#define AMR_MECH_BENCH_LIFT_MM   73    /* ★ 上下限位间距 = **75 mm**（2026-10-09 **实测**）。
                                          ⚠️ 先前填的 60 是口头值 ✗ ⇒ 打印会偏小 1.25 倍 ✗
                                             （与旋转"推算 890 vs 实测 178"同类：**别把估计值
                                               当实测值用** ✗）。span 本身不受此常量影响 ✓。 */
#define AMR_MECH_BENCH_LIFT_CAP_MS 300000u  /* 时间上限（3 趟行程足够 ✓） */

#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
#if AMR_MECH_BENCH_LIFT || AMR_MECH_BENCH_EDGE || AMR_MECH_BENCH_DEG || AMR_MECH_BENCH_MRAD_S
#error "Lift runtime and legacy mechanism benches cannot own the same actuator"
#endif
            {
                static amr_motor_status_t motor;
                static state_snapshot_t state;
                static lift_runtime_status_t runtime;
                taskENTER_CRITICAL();
                amr_motor_read_status(AMR_MOTOR_LIFT,&motor);
                taskEXIT_CRITICAL();
                state_snapshot_read(&state);
                /* A higher-priority CAN task may update sources during reads. */
                const amr_time_us_t nl=now_us();
                /* Runtime observes powered position holding. Mechanical brake
                 * feedback is absent; commissioning policy remains inhibited. */
#if AMR_ENABLE_VELOCITY_TOPICS
                amr_mechanism_topics_tick(nl);
#endif
                amr_lift_runtime_step(&motor,&state.safety,
                    amr_safety_motion_enabled()
#if AMR_ENABLE_VELOCITY_TOPICS
                    && amr_mechanism_topics_local_allowed()
#endif
                    ,
                    amr_safety_dir_allowed(AMR_MOVE_LIFT_UP),
                    amr_safety_dir_allowed(AMR_MOVE_LIFT_DOWN),NULL,nl,&runtime);
                /* ---- ADR-0002：上电自动 HOME（闸门 A）-----------------------
                   顺序在 runtime_step 之后：这一拍先让内核消费已有请求，
                   再决定要不要补一个自动 HOME，下一拍才会被内核看到。
                   ⚠️ GATE 默认 0 ⇒ 条件再全也不动，这是有意的安全默认。 */
#if AMR_LIFT_AUTOHOME
                {
                    static lift_autohome_t s_autohome;
                    static bool s_autohome_armed;
                    if (!s_autohome_armed) {
                        amr_lift_autohome_init(&s_autohome, 1u);
                        s_autohome_armed = true;
                    }
                    lift_autohome_inputs_t in;
                    memset(&in, 0, sizeof(in));
                    in.safety_ok       = (amr_safety_faults() == FAULT_BIT_NONE);
                    in.motion_allowed  = amr_safety_motion_enabled();
                    in.bms_ok          = state.bms.online && state.bms.data_valid;
                    in.motor_ready     = (motor.state == AMR_MOTOR_ST_READY);
                    in.feedback_ok     = runtime.feedback.position_valid
                                       && runtime.feedback.stopped_confirmed
                                       && runtime.feedback.holding_verified
                                       && (runtime.feedback.faults == 0u);
                    in.params_measured = runtime.motion_configured;
                    in.online          = runtime.online;
                    in.confirmed       = (AMR_LIFT_AUTOHOME_GATE != 0);
                    in.now             = nl;

                    mechanism_action_request_t req;
                    if (amr_lift_autohome_build(&s_autohome, &in, &req) == AMR_OK) {
                        (void)amr_lift_runtime_enqueue(&req);
                    }
                    amr_lift_autohome_observe(&s_autohome, &runtime.action);
                }
#endif
#if defined(AMR_ENABLE_LIFT_JOG_BENCH) && AMR_ENABLE_LIFT_JOG_BENCH
                const int32_t requested_target=amr_lift_jog_board_step(&motor,&state.safety,
                    amr_safety_motion_enabled(),amr_safety_dir_allowed(AMR_MOVE_LIFT_DOWN),
                    amr_safety_dir_allowed(AMR_MOVE_LIFT_UP),
                    runtime.online,nl);
#else
                const int32_t requested_target=runtime.drive_target;
#endif
                taskENTER_CRITICAL();
                if(runtime.begin_stop_check){
                    amr_motor_stop_verified(1u<<AMR_MOTOR_LIFT,nl);
#if !defined(AMR_ENABLE_ROTATE_ACTION) || !AMR_ENABLE_ROTATE_ACTION
                    amr_motor_stop_verified(1u<<AMR_MOTOR_ROTATE,nl);
#endif
                }
#if defined(AMR_ENABLE_LIFT_JOG_BENCH) && AMR_ENABLE_LIFT_JOG_BENCH
                if(amr_lift_jog_board_need_stop()){amr_motor_stop_verified(1u<<AMR_MOTOR_LIFT,nl);}
#endif
                /* Recheck safety and Agent after preemptible computation. */
                static lift_runtime_status_t latest;
                amr_lift_runtime_read(&latest);
                const bool local_home=AMR_ENABLE_VELOCITY_TOPICS && !latest.action.homed;
                const bool allowed=amr_safety_motion_enabled() && (latest.online || local_home) &&
#if defined(AMR_ENABLE_STARTUP_SUPERVISOR) && AMR_ENABLE_STARTUP_SUPERVISOR
                    amr_startup_axis_allowed(MECHANISM_LIFT,runtime.action.phase,nl) &&
#endif
                    latest.session_generation==runtime.session_generation &&
                    (requested_target==0 || amr_safety_dir_allowed(
#if defined(AMR_ENABLE_LIFT_JOG_BENCH) && AMR_ENABLE_LIFT_JOG_BENCH
                        requested_target<0?AMR_MOVE_LIFT_UP:AMR_MOVE_LIFT_DOWN));
#else
                        runtime.action.velocity_intent>0?AMR_MOVE_LIFT_UP:AMR_MOVE_LIFT_DOWN));
#endif
                const int32_t target=allowed?requested_target:0;
                /* Alternate zero order to avoid starving one node at SYNC gates. */
#if !defined(AMR_ENABLE_ROTATE_ACTION) || !AMR_ENABLE_ROTATE_ACTION
                static bool rotate_first;
                rotate_first=!rotate_first;
                if(rotate_first){(void)amr_motor_set_target(AMR_MOTOR_ROTATE,0);}
#endif
                const amr_rc_t output_rc=amr_motor_set_target(AMR_MOTOR_LIFT,target);
                amr_lift_runtime_report_output(target,output_rc);
#if defined(AMR_ENABLE_LIFT_JOG_BENCH) && AMR_ENABLE_LIFT_JOG_BENCH
                if(amr_lift_jog_board_report(target,output_rc,nl)){
                    amr_motor_stop_verified(1u<<AMR_MOTOR_LIFT,nl);
                }
#endif
#if !defined(AMR_ENABLE_ROTATE_ACTION) || !AMR_ENABLE_ROTATE_ACTION
                if(!rotate_first){(void)amr_motor_set_target(AMR_MOTOR_ROTATE,0);}
#endif
                if(target!=0 && output_rc!=AMR_OK && output_rc!=AMR_ERR_BUSY){
                    amr_motor_stop_verified(1u<<AMR_MOTOR_LIFT,nl);
                    (void)amr_motor_set_target(AMR_MOTOR_LIFT,0);
                }
                taskEXIT_CRITICAL();
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
                amr_rotate_board_step(now_us());
#endif
            }
#elif (AMR_MECH_BENCH_LIFT != 0)
            {
                /* ---- 举升标定：**上下限位之间 = 60 mm** ----
                   与旋转的三点不同（每一点都对应一条旋转踩过的坑）：
                     ① **60 mm 是外部真值** ⇒ 纯边沿法即可，**不用人读尺** ✓
                        （旋转靠"一圈 = 6283 mrad"这个先验 ✓，举升靠"60 mm" ✓）
                        输出 `60 × 65,536 ÷ Δinc` —— 与旋转同形，**正是参数的量纲** ✓
                        （⚠️ 是「每**驱动轴**转」，不是每电机转 ✗ —— 16 倍的教训 ✓）
                     ② **极性可自动判定** ✓：给一个方向走，看是 `IN00`（上）还是
                        `IN01`（下）先触发 ⇒ 立刻知道 `lift_pos_is_up` ✓
                        ⇒ 不必"目视 + 短脉冲" ✗（那一版要人盯着，且猜反时朝限位冲 ✗）
                     ③ **绝不"试 +、被拒就反向"** ✗✗ —— 门控的极性判据若与我们相反，
                        那个"反向"恰好是**继续顶进限位** ✗。
                        ⇒ 压着限位时**只允许"离开它"的方向**，被拒就**报错停** ✓；
                           并在起步后 1.5 s 用"**限位是否释放**"做方向正确性的闭环判据 ✓。

                   安全（举升独有 ✗）：**有重力 ⇒ 掉使能 = 自由下落** ⇒ 一次只做一个动作、
                   一到限位立即停 ✓；所有停车路径共用 **100 ms 节流** ✓（旋转的风暴教训 ✗）。 */
                static uint8_t       s_l_ph;       /* 0 选向；1 到第一端；2 离开；3 到另一端；4 完；9 错 */
                static int32_t       s_l_sign;     /* 当前方向符号（+1 / −1） */
                static int32_t       s_l_a;        /* 第一端位置 */
                static bool          s_l_up_is_pos;/**< 实测极性：+ 速度 = 上升 */
                static bool          s_l_start_lim;/**< 起步时压着的那一路（用于"释放"判据） */
                static amr_time_us_t s_l_t0;
                static amr_time_us_t s_l_step_at;  /* 本阶段起点（释放判据用） */
                static amr_time_us_t s_l_zero_at;
                const amr_time_us_t  nl = now_us();
                const bool           u  = amr_safety_channel_di(AMR_DI_IN00);  /* 上限位 */
                const bool           d  = amr_safety_channel_di(AMR_DI_IN01);  /* 下限位 */
                const bool           mp_up = false; /* ⚠️ 与台架参数 `lift_pos_is_up` **必须一致**：
                                                      门控用的就是它，这里只是把语义写显式 ✓ */
                amr_motor_status_t   ml;

                amr_motor_read_status(AMR_MOTOR_LIFT, &ml);
                if (ml.state != AMR_MOTOR_ST_READY) {
                    /* ⚠️ **"装眼睛"第一层**：运行中途掉出 READY 原先只是静默 `break` ✗
                       ⇒ 现场看到的是"机构忽然不动了"，而没有任何一条日志说明原因 ✗，
                         同时本块**仍在对着死驱动器猛发命令** ✗（实测 `fail` 会升到 ~40% ✗）。
                       ⇒ 现在：① 打一条**明确**的行 ✓；② 把 `st` 打出来以区分
                          `1=PROBING`（**正在重启** ⇒ 驱动器刚故障过 ✓）
                          `3=FAULT`  （**故障未恢复** ⇒ 需要看 0x603F ✓）；③ 立即停手 ✓。
                       ⚠️ 举升**带抱闸**（2026-10-09 确认）⇒ 掉使能时**不会自由下落** ✓，
                          但仍要停手：反复重启 + 顶着抱闸驱动 ⇒ 过热/过载 ⇒ 越掉越频繁 ✗。 */
                    if ((s_l_ph >= 1u) && (s_l_ph <= 5u)) {
                        printf("[lift-drv] 序列中途掉出 READY: st=%u"
                               " (1=PROBING 正在重启 / 3=FAULT) pos=%ld ph=%u ⇒ 停手 ✓\r\n",
                               (unsigned)ml.state, (long)ml.position_inc,
                               (unsigned)s_l_ph);
                        s_l_ph      = 9u;
                        s_l_zero_at = nl;
                    }
                    break;
                }
                if (s_l_t0 == 0u) {
                    s_l_t0 = nl;
                }
                if (amr_time_diff(nl, s_l_t0) >
                    (amr_time_us_t)AMR_MECH_BENCH_LIFT_CAP_MS * 1000u) {
                    if (amr_time_diff(nl, s_l_zero_at) >= 100000u) {
                        (void)amr_motor_all_stop();
                        s_l_zero_at = nl;
                    }
                    amr_mech_update(NULL, nl);
                    break;
                }

                /* ★ **状态字一变就打印** ✓（2026-10-09 新增）
                   为什么不能用 1 s 心跳 ✗：掉使能只持续几拍 ✓，而模块的 `st` 在整个
                   过程里**一直是 READY** ✗（它只反映自己的使能序列 ✓）⇒ 心跳必然错过 ✓。
                   `status_word` 由 **500 ms 的健康读**刷新 ✓ ⇒ 足够抓到持续数秒的异常 ✓。 */
                {
                    static uint16_t s_prev_sw;

                    if ((s_prev_sw != 0u) && (ml.status_word != s_prev_sw)) {
                        printf("[lift-drv] sw 0x%04X → 0x%04X  st=%u pos=%ld ph=%u\r\n",
                               (unsigned)s_prev_sw, (unsigned)ml.status_word,
                               (unsigned)ml.state, (long)ml.position_inc,
                               (unsigned)s_l_ph);
                    }
                    s_prev_sw = ml.status_word;
                }

                /* 诊断：每秒一行 ✓ —— 旋转最大的坑就是"没有打印 ⇒ 无法定位" ✗ */
                {
                    static amr_time_us_t s_l_log_at;

                    if (amr_time_diff(nl, s_l_log_at) >= 1000000u) {
                        s_l_log_at = nl;
                        printf("[lift-ph] ph=%u u=%u d=%u sign=%ld pos=%ld\r\n",
                               (unsigned)s_l_ph, (unsigned)(u ? 1u : 0u),
                               (unsigned)(d ? 1u : 0u), (long)s_l_sign,
                               (long)ml.position_inc);
                    }
                }

                /* ---- ★★ 两趟测量序列（2026-10-09 现场要求）★★ ----
                   ① 到**下限位** ⇒ ② **停 10 s**（人放尺/记零 ✓）⇒ ③ 上升到**上限位** ⇒ ④ 保持
                   ⇒ 人只需量"两端限位之间"一个距离 ✓ ⇒ span 与它相比即可 ✓。
                   ⚠️ **停留期间保持使能 + 零速**（`amr_mech_update(NULL,…)` ✓）
                      而不是断使能 ✗ —— 断使能会让抱闸抱上、位置漂一点 ✗，
                      而那正是接下来要量的那一段 ✓。
                   ⚠️ 每一趟都**持续下发**当前方向的命令 ✗（"等着看结果"是上一轮的 bug ✓）。 */
                if (s_l_ph < 20u) {
                    s_l_ph      = 20u;                 /* 本次一律走新序列 ⇒ 旧状态机不再进入 ✓ */
                    s_l_sign    = mp_up ? -1 : +1;     /* "下行"的符号（+ = 下降，已实测 ✓） */
                    s_l_step_at = nl;
                }
                if (s_l_ph >= 20u) {
                    if (s_l_ph == 20u) {               /* 20 = 走到下限位 */
                        if (d) {
                            s_l_a = ml.position_inc;
                            printf("[lift2] 下限位 a=%ld（起始端 ✓）⇒ 停留 10 s，请量尺\r\n",
                                   (long)s_l_a);
                            /* ★ 2026-10-09：**限位处不再去使能** ✗→✓
                               Kinco 手册 §5.6.2：去使能 ⇒ 抱闸**立刻断电**，
                               且要等"抱闸延时（默认 150 ms）"后才真正去使能；
                               而我们下一拍（10 ms）就反向给速度 ⇒
                               **电机已通电、抱闸还没开** ✗ ⇒ 顶闸/过流 ✗
                               ⇒ 驱动器撤使能（实测指纹 `sw 0x4637→0x4231` ✓）。
                               ⇒ 改为"零速 + 保持使能"：抱闸始终打开 ⇒ 无竞态 ✓。 */
                            amr_mech_update(NULL, nl);
                            s_l_ph      = 21u;
                            s_l_step_at = nl;
                            s_l_zero_at = nl;
                        } else {
                            amr_mech_cmd_t c;

                            c.lift_mm_s  = (amr_mm_s_t)s_l_sign * AMR_MECH_BENCH_LIFT_MM_S;
                            c.arm_mrad_s = 0;
                            c.enable     = true;
                            amr_mech_update(&c, nl);
                        }
                    } else if (s_l_ph == 21u) {        /* 21 = 停留 10 s */
                        static amr_time_us_t s_dw_log;

                        amr_mech_update(NULL, nl);     /* 使能 + 零速 ⇒ 刚性保持 ✓ */
                        if (amr_time_diff(nl, s_dw_log) >= 1000000u) {
                            s_dw_log = nl;
                            printf("[lift2] 停留 %u s / 10 s\r\n",
                                   (unsigned)(amr_time_diff(nl, s_l_step_at) / 1000000u));
                        }
                        if (amr_time_diff(nl, s_l_step_at) >= 10000000u) {
                            printf("[lift2] 停留结束 ⇒ 开始上行到上限位\r\n");
                            s_l_sign    = -s_l_sign;   /* 反向 = 上行 ✓ */
                            s_l_ph      = 22u;
                            s_l_step_at = nl;
                        }
                    } else if (s_l_ph == 22u) {        /* 22 = 上行到上限位 */
                        if (u) {
                            const int32_t span = (ml.position_inc > s_l_a)
                                                 ? (ml.position_inc - s_l_a)
                                                 : (s_l_a - ml.position_inc);
                            /* ×10 打一位小数 ✓（整数除法会把 5.51 截成 5 ✗） */
                            const int64_t x10 = (span != 0)
                                ? ((int64_t)AMR_MECH_BENCH_LIFT_MM * 65536LL * 10LL
                                   / (int64_t)span) : 0LL;

                            printf("[lift2] 上限位 b=%ld  span=%ld inc  ⇒"
                                   " 若行程=%d mm 则 lift_mm_per_rev=%ld.%ld\r\n",
                                   (long)ml.position_inc, (long)span,
                                   (int)AMR_MECH_BENCH_LIFT_MM,
                                   (long)(x10 / 10LL), (long)(x10 % 10LL));
                            amr_mech_update(NULL, nl);   /* 同上：不去使能 ✓ */
                            s_l_ph      = 23u;
                            s_l_zero_at = nl;
                        } else {
                            amr_mech_cmd_t c;

                            c.lift_mm_s  = (amr_mm_s_t)s_l_sign * AMR_MECH_BENCH_LIFT_MM_S;
                            c.arm_mrad_s = 0;
                            c.enable     = true;
                            amr_mech_update(&c, nl);
                        }
                    } else {                            /* 23 = 到顶后保持，并**自动再来一趟** */
                        static amr_time_us_t s_top_at;
                        static uint8_t       s_cyc;

                        /* 保持态也**不去使能** ✓（同上，避免抱闸断电-重开的 150 ms 竞态）。 */
                        amr_mech_update(NULL, nl);
                        /* ★ **故意反复** ✓：间歇故障不能靠等 ✗ —— 用次数把它跑成必然 ✓。
                           8 趟跑完仍不复现，**也是结论** ✓（说明与"连续反复"无关 ✓）。 */
                        if (s_top_at == 0u) {
                            s_top_at = nl;
                        } else if (amr_time_diff(nl, s_top_at) >= 1000000u) {
                            s_top_at = 0u;
                            s_cyc++;
                            /* ⚠️ 跑完 8 趟后**留在 ph=23**（= 保持 ✓）而不另设终态 ✗ ——
                               新设一个 ph 值会落进尾部"持续下发"分支 ⇒ 无限往复 ✗。 */
                            if (s_cyc == 8u) {
                                printf("[lift2] 往复 %u 趟结束 ⇒ 保持停止 ✓"
                                       "（无异常 = 与\"连续反复\"无关）\r\n",
                                       (unsigned)s_cyc);
                            } else if (s_cyc < 8u) {
                                printf("[lift2] 第 %u/8 趟 ⇒ 再次下行到下限位\r\n",
                                       (unsigned)(s_cyc + 1u));
                                s_l_sign    = mp_up ? -1 : +1;   /* 下行 ✓ */
                                s_l_ph      = 20u;               /* 回到"走到下限位" ✓ */
                                s_l_step_at = nl;
                            }
                        }
                    }
                    break;
                }

                if (s_l_ph == 0u) {
                    amr_mech_cmd_t c;
                    int32_t        sign;

                    if (u) {
                        sign = mp_up ? -1 : +1;   /* 上限位压着 ⇒ 只能"下" ✓ */
                    } else if (d) {
                        sign = mp_up ? +1 : -1;   /* 下限位压着 ⇒ 只能"上" ✓ */
                    } else {
                        sign = +1;                /* 悬空：任一方向都安全 ✓ */
                    }
                    c.lift_mm_s  = (amr_mm_s_t)sign * AMR_MECH_BENCH_LIFT_MM_S;
                    c.arm_mrad_s = 0;
                    c.enable     = true;
                    amr_mech_update(&c, nl);
                    /* ⚠️ `amr_mech_update()` **返回 void** ✗ ⇒ 没有错误码可查
                       （2026-10-09 编译期发现 ✗）⇒ "命令是否被门控拒了"**只能看结果** ✓：
                         · 起步时压着限位 ⇒ 看"限位是否释放"（ph=1 的检查一 ✓）
                         · 悬空起步     ⇒ 看"位置是否真的变了"（ph=1 的检查二 ✓）
                       这才是更硬的判据：**不依赖 API 语义，只看机械事实** ✓ */
                    s_l_sign      = sign;
                    s_l_start_lim = (u || d);
                    s_l_a         = ml.position_inc;   /* 起步位置（检查二用 ✓） */
                    s_l_step_at   = nl;
                    s_l_ph        = 1u;
                    break;
                }

                if (s_l_ph == 1u) {
                    /* 闭环判据：起步时若压着限位，1.5 s 内必须**释放** ✓；
                       没释放 ⇒ 方向反了（正在顶 ✗）⇒ 立即停 ✓ */
                    if (s_l_start_lim && (amr_time_diff(nl, s_l_step_at) > 1500000u) &&
                        (u || d)) {
                        printf("[lift] 1.5 s 后限位仍未释放 (u=%u d=%u) ⇒"
                               " **方向反了** ✗ 已停\r\n",
                               (unsigned)(u ? 1u : 0u), (unsigned)(d ? 1u : 0u));
                        (void)amr_motor_all_stop();
                        amr_mech_update(NULL, nl);
                        s_l_ph = 9u;
                        s_l_zero_at = nl;
                        break;
                    }
                    /* 检查二：**悬空起步**时无从判断"命令有没有被拒" ✗（返回 void ✓）
                       ⇒ 用机械事实代替：2 s 内位置必须变化，否则就是没动 ⇒ 报错停 ✓ */
                    if (!s_l_start_lim && (amr_time_diff(nl, s_l_step_at) > 2000000u) &&
                        (ml.position_inc == s_l_a)) {
                        printf("[lift] 2 s 位置未变 (pos=%ld) ⇒ 命令很可能被门控/PARAM 拒 ✗"
                               "（检查 `lift_pos_is_up`/`measured`/限位映射）已停\r\n",
                               (long)ml.position_inc);
                        (void)amr_motor_all_stop();
                        amr_mech_update(NULL, nl);
                        s_l_ph = 9u;
                        s_l_zero_at = nl;
                        break;
                    }
                    if (!u && !d) {
                        printf("[lift] 已离开起点限位 ⇒ 开始找第一端\r\n");
                        s_l_ph      = 5u;         /* 5 = 等第一端 */
                        s_l_step_at = nl;
                    } else {
                        /* ⚠️ **等待型阶段必须继续下发**当前方向的命令 ✗
                           否则只剩 ph=0 那一帧在生效（靠驱动器"保持上次设定值"✓
                           才勉强在动 ✗），而**反向时一帧都发不出去** ✗✗ ——
                           现场表现与"门控拒绝"完全相同 ✗（2026-10-09 实测踩到 ✓）。 */
                        amr_mech_cmd_t c;

                        c.lift_mm_s  = (amr_mm_s_t)s_l_sign * AMR_MECH_BENCH_LIFT_MM_S;
                        c.arm_mrad_s = 0;
                        c.enable     = true;
                        amr_mech_update(&c, nl);
                    }
                    break;
                }

                if (s_l_ph == 5u) {
                    /* ⑤ 等**第一端**。
                       ⚠️ 必须"**先离开、再到达**" ✗ —— 否则起点本就压着限位时，
                          会在**起步瞬间**就把"起点"误记成第一端 ✗
                          （2026-10-09 实测：`a=-10` 正是起步位置 ✗，
                            并据此把极性判反 ✗ ⇒ 门控随后禁掉了**唯一能上行的方向** ✗）。 */
                    if (u || d) {
                        s_l_up_is_pos = (s_l_sign > 0) ? u : d;
                        s_l_a         = ml.position_inc;
                        printf("[lift] 第一端 u=%u d=%u sign=%ld a=%ld"
                               " => lift_pos_is_up=%u\r\n",
                               (unsigned)(u ? 1u : 0u), (unsigned)(d ? 1u : 0u),
                               (long)s_l_sign, (long)s_l_a,
                               (unsigned)(s_l_up_is_pos ? 1u : 0u));
                        (void)amr_motor_all_stop();
                        amr_mech_update(NULL, nl);
                        s_l_sign    = -s_l_sign;
                        s_l_ph      = 2u;
                        s_l_step_at = nl;
                        s_l_zero_at = nl;
                    } else {
                        /* 等第一端期间**必须持续下发** ✓（同 ph=1 的说明） */
                        amr_mech_cmd_t c;

                        c.lift_mm_s  = (amr_mm_s_t)s_l_sign * AMR_MECH_BENCH_LIFT_MM_S;
                        c.arm_mrad_s = 0;
                        c.enable     = true;
                        amr_mech_update(&c, nl);
                    }
                    break;
                }

                if (s_l_ph == 2u) {
                    /* 等**离开**第一端（必须先离开，否则会把同一路的释放当成第二端 ✗） */
                    if (!u && !d) {
                        s_l_ph      = 3u;
                        s_l_step_at = nl;
                    } else if (amr_time_diff(nl, s_l_step_at) > 3000000u) {
                        printf("[lift] 反向 3 s 仍未离开限位 ⇒ 已停\r\n");
                        (void)amr_motor_all_stop();
                        amr_mech_update(NULL, nl);
                        s_l_ph = 9u;
                        s_l_zero_at = nl;
                    } else {
                        /* ★ **这就是上一跑的 bug 所在** ✗：此处原先直接 `break`，
                           于是"反向"从未被下发过 ✗ ⇒ 机构贴在上限位不动 ✓
                           （`s_l_sign` 已在第一端处翻转 ✓）。 */
                        amr_mech_cmd_t c;

                        c.lift_mm_s  = (amr_mm_s_t)s_l_sign * AMR_MECH_BENCH_LIFT_MM_S;
                        c.arm_mrad_s = 0;
                        c.enable     = true;
                        amr_mech_update(&c, nl);
                    }
                    break;
                }

                if ((s_l_ph == 3u) && (u || d)) {
                    /* 到另一端 ⇒ Δinc = 全行程 ⇒ 直接给出参数值 ✓ */
                    const int32_t span = (ml.position_inc > s_l_a)
                                         ? (ml.position_inc - s_l_a)
                                         : (s_l_a - ml.position_inc);

                    printf("[lift] span=%ld inc = %d mm => lift_mm_per_rev=%ld"
                           "  (+速度 = %s)\r\n",
                           (long)span, (int)AMR_MECH_BENCH_LIFT_MM,
                           (long)((span != 0)
                                  ? ((int64_t)AMR_MECH_BENCH_LIFT_MM * 65536LL
                                     / (int64_t)span) : 0LL),
                           s_l_up_is_pos ? "上升" : "下降");
                    (void)amr_motor_all_stop();
                    amr_mech_update(NULL, nl);
                    s_l_ph      = 4u;
                    s_l_zero_at = nl;
                    break;
                }

                /* 4（完）/ 9（错）：保持停，**节流** ✓ */
                if ((s_l_ph == 4u) || (s_l_ph == 9u)) {
                    if (amr_time_diff(nl, s_l_zero_at) >= 100000u) {
                        (void)amr_motor_all_stop();
                        s_l_zero_at = nl;
                    }
                    amr_mech_update(NULL, nl);
                } else {
                    /* 持续朝当前方向走（1/2/3 阶段的驱动） */
                    amr_mech_cmd_t c;

                    c.lift_mm_s  = (amr_mm_s_t)s_l_sign * AMR_MECH_BENCH_LIFT_MM_S;
                    c.arm_mrad_s = 0;
                    c.enable     = true;
                    amr_mech_update(&c, nl);
                }
            }
#elif (AMR_MECH_BENCH_EDGE != 0)
            {
                /* ---- 边沿法标定：**用旋转限位（IN02）做基准，一圈 = 两次触发之间** ----
                   ① 等 IN03 上升沿 ⇒ 记 a
                   ② 等它落下
                   ③ 等下一次上升沿 ⇒ 记 b ⇒ c = b − a ⇒ 打印 `mrad_per_rev`
                   全程"命令持续转"，碰到限位边沿就**硬停** ⇒ 不需要人读角度 ✓。
                   ⚠️ 量测的 c 同时就是**实时角度换算的分母**：
                      角度 = (pos − 零点) × 6283 / c。 */
                static uint8_t       s_e_ph;    /* 0 退让；1 等 a；2 等离；3 等 b；4 完 */
                static int32_t       s_e_a;
                static amr_time_us_t s_e_t0;
                static amr_time_us_t s_e_zero_at;  /**< 硬停的节流时刻（见下方说明） */
                const amr_time_us_t  n2  = now_us();
                /* ⚠️⚠️ 2026-10-09 现场更正：**本车没有"旋转原点"** ——
                   **旋转限位实际接在 IN02 上**（我原先按 IN03 读 ✗）。
                   上一轮"转了整整一圈、却一个边沿都没认到"就是这个原因 ✓。
                   ⇒ `docs/pin-map.md` 的通道表需同步改 ✓。 */
                const bool           lim = amr_safety_channel_di(AMR_DI_IN02);
                amr_motor_status_t   m;

                amr_motor_read_status(AMR_MOTOR_ROTATE, &m);
                if (m.state != AMR_MOTOR_ST_READY) {
                    break;
                }
                if (s_e_t0 == 0u) {
                    s_e_t0 = n2;
                }
                if (amr_time_diff(n2, s_e_t0) >
                    (amr_time_us_t)AMR_MECH_BENCH_CAP_MS * 1000u) {
                    /* ⚠️⚠️ **硬停必须限频**（2026-10-09 实测根因）。
                       本分支每 10 ms 执行一次，`amr_motor_all_stop()` 一次发
                       **4 帧**（全部角色）⇒ 不限频就是 **400 帧/秒** ✗ ⇒
                       邮箱常年满 ⇒ `fail` 45%+、驱动器掉使能（`sw` 退回 `4231`）、
                       运动中速度指令大量被拒（**实际转速只有指令的 1/6**）✗。
                       ⇒ 与其它停车路径同一条闸：**100 ms 一次**（40 帧/秒）✓。 */
                    if (amr_time_diff(n2, s_e_zero_at) >= 100000u) {
                        (void)amr_motor_all_stop();
                        s_e_zero_at = n2;
                    }
                    amr_mech_update(NULL, n2);
                    break;
                }

                /* 诊断：每秒一次当前阶段 —— 卡住时看它停在哪一步（见上一轮"无 [cal]"✗） */
                {
                    static amr_time_us_t s_e_log_at;

                    if (amr_time_diff(n2, s_e_log_at) >= 1000000u) {
                        s_e_log_at = n2;
                        printf("[cal-ph] ph=%u lim=%u a=%ld pos=%ld\r\n",
                               (unsigned)s_e_ph, (unsigned)(lim ? 1u : 0u),
                               (long)s_e_a, (long)m.position_inc);
                    }
                }

                if (s_e_ph == 0u) {
                    /* ① **先退离限位**。
                       ⚠️ 2026-10-09 实测：起点**已经压着限位**时，光"等它离开"
                          永远等不到 ⇒ 机构原地顶住、一帧都不动 ✗。
                       ⇒ 主动**反向**退让，直到限位释放。 */
                    if (lim) {
                        amr_mech_cmd_t c;

                        c.lift_mm_s  = 0;
                        c.arm_mrad_s = -AMR_MECH_BENCH_DEG_SPEED_MRAD_S;  /* 反向 */
                        c.enable     = true;
                        amr_mech_update(&c, n2);
                        break;
                    }
                    s_e_ph = 1u;
                } else if ((s_e_ph == 1u) && lim) {
                    s_e_a  = m.position_inc;        /* ② 第一次到限位 ⇒ 记 a */
                    s_e_ph = 2u;
                } else if ((s_e_ph == 2u) && !lim) {
                    s_e_ph = 3u;                    /* ③ 离开限位 */
                } else if ((s_e_ph == 3u) && lim) {
                    const int32_t cc = m.position_inc - s_e_a;   /* ④ 一圈 */

                    /* ⚠️ 标签必须写清**量纲**：这个数是 **Q16 的 mrad/inc**，
                       不是"每圈的 mrad" ✗ —— 2026-10-09 实测打印 `178`，
                       我一度以为标定错了；其实 178/65536 = 2.7167e-3 mrad/inc
                       ⇒ ×232 万 inc = 6283 mrad ✓ = 2π ✓ 完全正确 ✓。
                       所以**同时**打出 Q16 值与人类可读的 mrad/rev ✓。 */
                    /* ⚠️ 这个数**同时**是两件事，但**只有一个是本模块的单位** ✓：
                         `6283×65536 ÷ c` = 6283 ÷ (c ÷ 65536)
                         ① = **`arm_mrad_per_rev`**（mrad / **驱动轴转**）← **本模块用的** ✓
                         ② = mrad/inc × 65536（Q16）—— 数学上相等，**但不是参数单位** ✗
                        ⇒ 实测 c=2,312,536 ⇒ **178.06** ⇒ 与台架参数一致 ✓（旧推算 890 ✗ 大 5 倍）。 */
                    {
                        const int64_t per_drv_rev = (cc != 0)
                                                    ? (6283LL * 65536LL / (int64_t)cc) : 0LL;

                        printf("[cal] a=%ld b=%ld c=%ld inc/rev"
                               " => arm_mrad_per_rev=%ld\r\n",
                               (long)s_e_a, (long)m.position_inc, (long)cc,
                               (long)per_drv_rev);
                    }
                    (void)amr_motor_all_stop();
                    amr_mech_update(NULL, n2);
                    s_e_ph = 4u;
                    break;
                }

                if (s_e_ph == 4u) {
                    /* ⚠️ **硬停必须限频**（与 cap 分支同一条闸）。
                       本分支每 10 ms 执行，`amr_motor_all_stop()` 一次发 4 帧 ⇒
                       不限频就是 **400 帧/秒** ✗ —— 2026-10-09 实测确认：
                       标定一结束，`fail` 立刻从 4.8% 弹回 **40%** ✓。 */
                    if (amr_time_diff(n2, s_e_zero_at) >= 100000u) {
                        (void)amr_motor_all_stop();
                        s_e_zero_at = n2;
                    }
                    amr_mech_update(NULL, n2);
                } else {
                    amr_mech_cmd_t c;

                    c.lift_mm_s  = 0;
                    c.arm_mrad_s = AMR_MECH_BENCH_DEG_SPEED_MRAD_S;
                    c.enable     = true;
                    amr_mech_update(&c, n2);
                }
            }
#elif (AMR_MECH_BENCH_DEG != 0)
            {
                /* ---- 旋转位移标定：转到"我们以为的 N 度"就停 ----
                   ⚠️ 判据是**编码器积分**（`0x6063`，来自 TPDO2），不是定时：
                      所以停止点精确、动作有界，而人只需读实际转了多少度。
                   ⚠️ 三道停止路径（上次事故的教训：台架会动，"停"不能只靠一条）：
                      ① 到目标 ⇒ 硬停  ② 时长超限 ⇒ 硬停  ③ 增量超目标 2 倍 ⇒ 硬停 */
                static bool          s_deg_armed;
                static amr_time_us_t s_deg_t0;
                static int32_t       s_deg_pos0;
                const amr_time_us_t  now = now_us();
                amr_motor_status_t   m;
                int32_t              tgt_inc;
                int32_t              delta;

                amr_motor_read_status(AMR_MOTOR_ROTATE, &m);
                if (m.state != AMR_MOTOR_ST_READY) {
                    break;                      /* 序列还没跑完 */
                }

                /* N 度 → mrad → 驱动轴转 → inc（按占位标度） */
                tgt_inc = (int32_t)(((int64_t)AMR_MECH_BENCH_DEG * 6283 / 360)
                                    * (int64_t)AMR_CHASSIS_INC_PER_REV
                                    / (int64_t)AMR_MECH_BENCH_PLACEHOLDER_MRAD_PER_REV);

                if (!s_deg_armed) {
                    /* ⚠️ "起步前必须静止"这条守卫**只能管到这里**。
                       2026-10-09 实测教训：它原先写在上面（每拍都执行）⇒
                       一转起来 `velocity != 0` 恒成立 ⇒ **到目标判断与两道兜底
                       全被跳过** ⇒ 托盘越过目标 25,000 inc 仍不停，只能断电。
                       ⇒ 守卫放在"武装"分支内，运动中不再短路后面的判断。 */
                    if (m.velocity != 0) {
                        break;                  /* 上一轮没停干净，先别开始 */
                    }
                    s_deg_armed = true;
                    s_deg_t0    = now;
                    s_deg_pos0  = m.position_inc;
                    break;                      /* 先记基准，下一拍再动 */
                }

                delta = m.position_inc - s_deg_pos0;

                if ((amr_time_diff(now, s_deg_t0) >
                     (amr_time_us_t)AMR_MECH_BENCH_CAP_MS * 1000u) ||
                    (delta > tgt_inc * 2) || (delta < -tgt_inc * 2)) {
                    (void)amr_motor_all_stop();     /* 兜底：硬停 */
                    amr_mech_update(NULL, now);
                    break;
                }

                if (delta >= tgt_inc) {
                    (void)amr_motor_all_stop();     /* 到目标：硬停，不只靠"发 0" */
                    amr_mech_update(NULL, now);
                } else {
                    amr_mech_cmd_t c;

                    c.lift_mm_s  = 0;
                    c.arm_mrad_s = AMR_MECH_BENCH_DEG_SPEED_MRAD_S;
                    c.enable     = true;
                    amr_mech_update(&c, now);
                }
            }
#elif (AMR_MECH_BENCH_MRAD_S != 0)
            {
                static amr_time_us_t s_mech_ready_at;
                const amr_time_us_t  now = now_us();
                amr_motor_status_t   m;

                /* ① 等托盘真的就绪（使能序列可能还要几秒） */
                amr_motor_read_status(AMR_MOTOR_ROTATE, &m);
                if (m.state != AMR_MOTOR_ST_READY) {
                    break;
                }

                /* ② 就绪后再等 `AMR_MECH_BENCH_DELAY_MS`，给人就位的时间 */
                if (s_mech_ready_at == 0u) {
                    s_mech_ready_at = now;
                    break;
                }
                if (amr_time_diff(now, s_mech_ready_at) < (amr_time_us_t)AMR_MECH_BENCH_DELAY_MS * 1000u) {
                    break;
                }

                /* ③ 动 `AMR_MECH_BENCH_MS` 毫秒，然后**主动停** */
                if (amr_time_diff(now, s_mech_ready_at) <
                    (amr_time_us_t)(AMR_MECH_BENCH_DELAY_MS + AMR_MECH_BENCH_MS) * 1000u) {
                    amr_mech_cmd_t c;

                    c.lift_mm_s  = 0;
                    c.arm_mrad_s = AMR_MECH_BENCH_MRAD_S;
                    c.enable     = true;
                    amr_mech_update(&c, now);
                } else {
                    /* ⚠️⚠️ **2026-10-09 实测教训：不能只靠"不再给命令"。**
                       上一版这里只调 `amr_mech_update(NULL, …)`，结果托盘**连转 6 分钟
                       不停**（`pos` 从 29k 涨到 364k，恒定 0.9 rpm）—— 而那正是本工程
                       文档反复写着的一句：**"不发送 ≠ 停止"**。
                       ⇒ 现在窗口一结束就**硬停**（`amr_motor_all_stop()` 显式发 0），
                         并且**每个 10 ms 拍都发**，不再依赖"到期才发一次"的判断。
                       ⚠️ 台架场景下它同时停行走 —— 这是有意的：台架时车本就不该动，
                         而"停一切"比"精确地停某一个"更难写错。 */
                    (void)amr_motor_all_stop();
                    amr_mech_update(NULL, now);
                }
            }
#else
            amr_mech_update(NULL, now_us());
#endif
            {
                /* 静态工作区避免占用2KB机构任务栈；仅只读采集。 */
                static amr_motor_status_t lift_feedback, rotate_feedback;
                static state_mechanism_t feedback;
                taskENTER_CRITICAL();
                amr_motor_read_status(AMR_MOTOR_LIFT, &lift_feedback);
                amr_motor_read_status(AMR_MOTOR_ROTATE, &rotate_feedback);
                taskEXIT_CRITICAL();
                amr_mechanism_status_capture(&lift_feedback, &rotate_feedback,
                                             now_us(), &feedback);
#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
                static lift_runtime_status_t runtime_state;
                amr_lift_runtime_read(&runtime_state);
                amr_lift_runtime_merge_state(&runtime_state,&feedback);
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
                static rotate_runtime_status_t rotate_state;
                amr_rotate_runtime_read(&rotate_state);
                amr_rotate_runtime_merge_state(&rotate_state,&feedback);
#endif
                state_snapshot_set_mechanism(&feedback);
            }
            break;

        case AMR_WD_DEVICE:
#if defined(AMR_ENABLE_BMS_TCP) && AMR_ENABLE_BMS_TCP
            amr_bms_task_step(now_us());
#endif
            /* TODO(charge): charge_flow
                                ⇒ 里程碑 M5（安全和辅助设备） */
            break;

        case AMR_WD_DMX:
            /* ★ 2026-10-10 灯带 DMX512 上线（板载 SP485：PB10=J1.15→灯带485A）。
               协议/组帧见 interfaces/dmx_device.h，波形见 interfaces/dmx_link.h。

               ★ 物理参数已实测锁定（见 amr_dmx_default_cfg）：
                   · 通道映射：1~4=右前、5~8=左前、9~12=左后、13~16=右后
                   · 槽位顺序：**R,W,G,B**（三轮观察交叉验证）

               本任务是**渲染器**：每 20 ms 取一次"最高优先级的有效场景"
               （`amr_dmx_active_scene`），组帧后发送。场景来源：
                   · 主控 `light_cmd`（micro-ROS，见 microros_task.c）→ NORMAL/CHARGING
                   · 本地安全（急停/故障）→ SAFETY，最高优先级覆盖
               无任何有效层时渲染全灭（失效安全：宁可灭，不显示不确定颜色）。 */
            {
                static bool           s_dmx_ready;
                static amr_dmx_cfg_t  s_cfg;
                /* ★ 帧缓冲必须是 static：513 字节放不进 DmxTask 的 1 KB 栈
                   （task_table.h 里 stack_words = 256）。DmxTask 单任务、无
                   重入，static 是安全的。 */
                static uint8_t        s_frame[AMR_DMX_FRAME_LEN];
                const amr_time_us_t    nl = now_us();
                amr_dmx_scene_t        scene;
                unsigned               len = 0u;
                unsigned               i;
                amr_rc_t               send_result = AMR_ERR_NOT_READY;

                if (!s_dmx_ready) {
                    if (amr_dmx_link_init() != AMR_OK) {
                        break;              /* USART3 起不来就别刷帧 */
                    }
                    amr_dmx_default_cfg(&s_cfg);
                    /* 层静态初始化为空；不reset，避免清掉安全任务已提交的场景。 */
                    s_dmx_ready = true;
                }

                /* 取当前生效场景（最高优先级有效层；无有效层 ⇒ 全灭）。 */
                amr_dmx_expire(nl);
                (void)amr_dmx_active_scene(&scene);

                if (amr_dmx_build_frame(&s_cfg, &scene, nl,
                                        s_frame, sizeof(s_frame), &len) == AMR_OK) {
                    send_result = amr_dmx_link_send(s_frame, len);
                }

                /* 诊断：**只写快照，不 printf**。
                   本任务栈 1 KB（256 words），newlib-nano 的 printf 固定开销
                   就数百字节 ⇒ 放进来必然溢出，configCHECK_FOR_STACK_OVERFLOW=2
                   会当场复位。2026-10-10 首版就是这么复位的（只发出 1 行日志）。
                   ⇒ 按工程规矩：L2 只放纯数据，由 2 KB 栈的 DiagnosisTask 打印。 */
                {
                    state_dmx_t d = {0};

                    d.frames   = amr_dmx_link_frames();
                    d.errors   = amr_dmx_link_errors();
                    d.last_hal_error = amr_dmx_link_last_hal_error();
                    d.last_error_ms = amr_dmx_link_last_error_ms();
                    d.lamp     = 0u;                    /* 渲染模式，无"当前档" */
                    d.shift    = 0u;
                    d.start_ch = (uint8_t)s_cfg.start_ch[0u];
                    d.len      = (uint8_t)len;
                    /* 帧覆盖的最大通道 = len-1（len 含 Start Code）。 */
                    d.ch_max   = (len > 0u) ? (uint8_t)(len - 1u) : 0u;
                    d.de       = amr_dmx_link_de_state();
                    d.sampled = true;
                    d.last_send_ok = (send_result == AMR_OK);
                    d.stamp = now_us();
                    for (i = 0u; i < AMR_DMX_LAMPS; i++) {
                        d.target_rgb[3u * i]     = scene.lamp[i].r;
                        d.target_rgb[3u * i + 1u] = scene.lamp[i].g;
                        d.target_rgb[3u * i + 2u] = scene.lamp[i].b;
                        d.mode[i]    = (uint8_t)scene.lamp[i].mode;
                        d.freq_hz[i] = scene.lamp[i].freq_hz;
                    }
                    state_snapshot_set_dmx(&d);
                }
            }
            break;

        default:
            /* SupervisorTask 有独立的任务体（见 supervisor.c）；
               MicroRos / Storage 是事件驱动，不走这里。 */
            break;
    }
}

/* ------------------------------------------------------------------ */
/* 任务体                                                              */
/* ------------------------------------------------------------------ */

/**
 * @brief 通用周期任务体 —— 由任务表驱动，不必为每个任务写一份。
 *
 * 顺序很重要：**先上报健康位，再做本周期的工作**。
 * 反过来会让"本周期工作耗时过长"表现为"下一个周期才超期"，
 * 把故障时间点向后偏移一个周期，日志与现场就对不上了。
 */
static void periodic_task_body(void *argument)
{
    const amr_task_desc_t *d = (const amr_task_desc_t *)argument;
    TickType_t last_wake = xTaskGetTickCount();

    for (;;) {
        (void)watchdog_service_alive(d->id, now_us());
        if(d->id==AMR_WD_DIAG){watchdog_service_diag_phase(AMR_WD_DIAG_BEGIN,now_us());}

        task_tick(d);
        if(d->id==AMR_WD_DIAG){watchdog_service_diag_phase(AMR_WD_DIAG_END,now_us());}

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(d->period_ms));
    }
}

/**
 * @brief 事件驱动任务体。
 *
 * 事件驱动任务**不参与一级看门狗**（见 task_table.h）：
 * 它们的静默是正常状态，纳入健康位汇总等于保证误复位。
 *
 * 骨架阶段没有事件源，先永久阻塞在任务通知上 —— 用阻塞而不是空转，
 * 否则一个最低优先级的任务会持续吃掉空闲时间，掩盖真实的 CPU 占用率。
 */
static void event_task_body(void *argument)
{
    (void)argument;

    for (;;) {
        (void)ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        /* 事件驱动任务各要接什么 —— 两个模块**不在同一个里程碑**：
              MicroRosTask -> app_bridge / xrce_transport
                              ⇒ 对应 **M2「主链路」**（micro-ROS over UDP）
              StorageTask  -> storage_service / param_manager
                              ⇒ 对应 **M5/M6**（落盘与参数持久化）
           2026-09-30 补注：这两条原先挤在一句 `TODO(P6)` 里，导致 M2 在代码中
           完全不可见 —— 排查"micro-ROS 为什么还没做"时，从代码里看不出它属于
           哪一步。里程碑对应关系必须显式写出来，不能靠阶段号隐式携带。 */
    }
}

/* ------------------------------------------------------------------ */
/* 创建                                                                */
/* ------------------------------------------------------------------ */

amr_rc_t amr_tasks_start(void)
{
    const amr_task_desc_t *tbl;
    StackType_t *next;
    size_t count;
    size_t i;

    tbl = amr_task_table(&count);

    if (count != (size_t)AMR_WD_COUNT) {
        /* 任务表与看门狗枚举数量不符：说明两边脱节了。
           与其带着错位跑起来，不如在启动阶段明确失败。 */
        return AMR_ERR_PARAM;
    }

    /* 健康位表必须先于任务创建而清空：任务一旦跑起来就会上报。 */
    {
        const volatile uint32_t *uid=(const volatile uint32_t *)UINT32_C(0x1fff7a10);
        /* Startup only: bounded RNG polling, restore peripheral ownership.
         * Separate cold boots without claiming CCM survives loss of power. */
        const uint32_t clocks=RCC->AHB2ENR;
        RCC->AHB2ENR|=RCC_AHB2ENR_RNGEN;(void)RCC->AHB2ENR;
        const uint32_t control=RNG->CR;uint32_t nonce=0;
        RNG->CR=RNG_CR_RNGEN;
        for(unsigned tries=0;tries<65536u;tries++){
            const uint32_t status=RNG->SR;
            if(status&(RNG_SR_CECS|RNG_SR_SECS))break;
            if(status&RNG_SR_DRDY){nonce=RNG->DR;break;}
        }
        RNG->CR=control;RCC->AHB2ENR=clocks;
        amr_trace_init(uid[0]^uid[1]^uid[2],amr_watchdog_reset_cause(),nonce);
    }
    watchdog_service_init();

    /* Initialize cross-task snapshots before any task can read or write them. */
    amr_host_link_init();
#if AMR_ENABLE_VELOCITY_TOPICS
    amr_velocity_topics_init();
#endif
    state_snapshot_init();
#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
    /* Local generation only; not a persistent boot nonce for public ROS goals. */
    (void)amr_lift_runtime_init(&amr_lift_config,1u,now_us());
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
    (void)amr_rotate_runtime_init(&amr_rotate_config,1u,now_us());
#endif

    /* 安全状态同样要在任务跑起来之前就绪。
       注意 amr_safety_init() 之后 amr_safety_motion_enabled() 返回 **false**
       （"尚未收到任何表决输入"），直到 SafetyTask 跑完第一拍 —— 这正是
       要的上电行为：没读到输入之前不许动。 */
    amr_safety_init();
#if defined(AMR_ENABLE_BMS_TCP) && AMR_ENABLE_BMS_TCP
    amr_bms_motion_guard_init(true);
#else
    amr_bms_motion_guard_init(false);
#endif
    amr_safety_channel_init();
#if defined(AMR_ENABLE_STARTUP_SUPERVISOR) && AMR_ENABLE_STARTUP_SUPERVISOR
    {
        const amr_startup_config_t cfg={
            .readonly=AMR_STARTUP_READONLY!=0
#if AMR_OTA_APP
                || amr_ota_app_readonly()
#endif
                ,.in03_enabled=AMR_STARTUP_IN03_ENABLED!=0,
            /* Native velocity integration: normal boot homes locally after
             * self-test. Fault recovery always retains the IN03 requirement. */
#if defined(AMR_ENABLE_VELOCITY_TOPICS) && AMR_ENABLE_VELOCITY_TOPICS
            .require_manual_boot=
                amr_startup_manual_boot(amr_watchdog_reset_cause())
#if AMR_OTA_APP
                || amr_ota_app_manual_required()
#endif
                ,
#else
            .require_manual_boot=true,
#endif
            .timing={.io_ttl_us=100000u,.drive_ttl_us=1500000u,.hold_ttl_us=100000u,
                .bms_ttl_us=3000000u,.debounce_us=50000u,.reset_timeout_us=1000000u}};
        const amr_rc_t rc=amr_startup_init(&cfg);
        if(rc!=AMR_OK){return rc;}
    }
#endif

    /* ------------------------------------------------------------------
     * 正式电机栈：这里只做**绑定与参数**，不产生任何总线动作。
     * （使能序列由 canopen_tick 在 NMT 之后发起，见 AMR_MOTOR_AUTO_START）
     * ------------------------------------------------------------------ */
    amr_canopen_init(&s_canopen_ops);
    amr_canopen_set_diag_clock(now_us);
    amr_can_bus_set_tx_clock(now_us);
    amr_motor_init();
#if defined(AMR_ENABLE_LIFT_ACTION) && AMR_ENABLE_LIFT_ACTION
    amr_motor_enable_lift_target_poll(true);
#endif
#if defined(AMR_ENABLE_ROTATE_ACTION) && AMR_ENABLE_ROTATE_ACTION
    amr_motor_enable_rotate_target_poll(true);
#endif
#if defined(AMR_ENABLE_ROTATE_AUDIT) && AMR_ENABLE_ROTATE_AUDIT
    amr_motor_enable_rotate_audit(true);
#endif
#if defined(AMR_ENABLE_LIFT_AUDIT) && AMR_ENABLE_LIFT_AUDIT
    amr_motor_enable_lift_audit(true);
#endif
#if defined(AMR_ENABLE_MICROROS) && AMR_ENABLE_MICROROS
    amr_motor_enable_velocity_poll(true);
    amr_motor_enable_position_poll(true);
#endif
    amr_motion_init();
    /* ⚠️ 机构参数**仍未实测完**（行程、每驱动轴转的位移，见指南 15 章）⇒ 这里不设参数，
       `measured` 保持 false，机构命令一律被拒。这是**有意的初值**：若默认 true，
       上电到参数写入之间就会拿 0 去换算并下发。

       ✅ **2026-10-09 已实测到一项：旋转的方向极性。**
          「正速度 ⇒ 俯瞰**顺时针**」⇒ `arm_pos_is_cw = true`。
          依据：台架给 `+16,148`（≈0.9 rpm 驱动轴）时，托盘**朝车头右侧转**
          （现场目视；与 `pos` 递增一致）。
          ⚠️ 但**每驱动轴转的位移仍未实测** ⇒ 单个 `measured` 位表达不了"一半可信"，
             所以它**保持 false**，等位移一起测出来再置真。 */
    amr_mech_init();

/* ★ 边沿法标定（限位两次触发之间 = 一整圈）：0 = 关。实现在 AMR_WD_MECHANISM 里。
   它比"转到我们以为的 N 度"可靠：**不需要人读角度**，误差只剩限位的重复精度。 */
/* ★ 边沿法标定宏**已上移到使用点之前**（见 AMR_WD_MECHANISM 上方）：
   ⚠️ 原先就写在这里，而 `#if` 在 3260 行 ⇒ **使用早于定义** ⇒ 未定义标识符按 0
   ⇒ 整块被静默剔除（无任何警告 ✗）⇒ 2026-10-09 实测发现。 */

#if (AMR_MECH_BENCH_LIFT != 0) || (AMR_MECH_BENCH_EDGE != 0) || (AMR_MECH_BENCH_DEG != 0) || (AMR_MECH_BENCH_MRAD_S != 0)
    /* ⚠️⚠️ **只为放行台架而临时把 `measured` 置 true** —— 里面的数值**不是实测值**，
       正常构建下这段代码不参与编译，`measured` 保持 false ⇒ 机构命令一律被拒。
       台架跑完、把极性与标度填成实测值之后，这段才算真正完成使命。 */
    {
        amr_mech_params_t mp;

        (void)memset(&mp, 0, sizeof(mp));
        mp.lift_pos_is_up   = false;    /* ★ **本轮要实测的第一项就是它**（+速度是否为"上升"）。
                                          ⚠️ 举升块里的 `mp_up` 常量**必须与本值一致** ——
                                             它决定"压着限位时往哪边走"，就是门控的判据 ✓ */
        mp.arm_pos_is_cw    = true;    /* ★ **本次台架要检验的假设**：正 = 顺时针 */
        mp.lift_mm_per_rev  = 5;       /* ✅ **实测 5.36**（= 73 mm × 65,536 ÷ span 892,347 ✓）
                                          ⚠️ 类型是**整数 mm** ✗ ⇒ 只能存 5 ⇒ **偏 6.7%** ✗。
                                             真值需亚毫米分辨率 ⇒ **应收尾为 µm（存 5361）** ✓，
                                             与 `to_drive()` 的量纲一起改 ✓（见文档待办 ✓）。 */
        mp.arm_mrad_per_rev = 178;     /* ✅ **已实测**（2026-10-09 边沿法，限位两次触发之间）。
                                          推导：托盘一转 = **2,312,536 inc**
                                            ÷ 65,536（编码器每**驱动轴**转）
                                            = **35.29 驱动轴转 / 托盘转**
                                          ⇒ 6283 mrad ÷ 35.29 = **178.06 mrad / 驱动轴转** ✓
                                          （两次量测 2,312,536 / 2,312,784 ⇒ 重复性 0.011% ✓；
                                            限位触发点重复性 48 inc ≈ 0.49 mrad ✓）

                                          ⚠️ 旧值 **890** 是**按单对齿轮推算**的（6283×33/233
                                             ⇒ 7.06:1）✗ —— 实际 35.29:1，**大了 5 倍** ✗。
                                             若沿用 890，所有机构速度指令会**发小 5 倍**，
                                             而"看起来照样能动" ⇒ 典型静默错误。
                                          ⚠️ 量纲是「**每驱动轴转**」：驱动器 0x6063 数的是
                                             减速箱中间那根轴，**不是托盘轴**（同 §底盘 的教训）。 */
        mp.lift_max_mm_s    = 10;  /* 台架：标定速度 5 mm/s ⇒ 上限须 > 5，否则被 PARAM 拒 ✗ */
        mp.arm_max_mrad_s   = 1000;    /* 台架：第二速度取 700 mrad/s ⇒ 上限须 > 700，
                                          否则命令被 PARAM 拒掉、机构一动不动 ✗
                                          （现场表现为"换个速度就不动了"，最难查 ✗） */
        mp.measured         = true;    /* ⚠️ 仅台架 */
        (void)amr_mech_set_params(&mp);
    }
#endif

    /* 机械参数 —— 2026-10-08 确定，所以 measured = true（上电即可用）。
       轮半径 100（直径 200）/ 轮距 785（实测：两轮外侧面总宽 820 − 轮宽 35）
       / 减速比 **227/100 = 2.27**。

       ⚠️⚠️ **这里的"减速比"是「驱动轴 → 轮」，不是「电机 → 轮」**（2026-10-08 台架实测）：
          铭牌上的 15 是电机→轮 ✓（没错），但**驱动器的 `0x6063`/`0x606C`
          量的是它自己那根轴** —— 而那根轴在减速箱中间。
          实测（编码器增量 ÷ **人工数的轮转数**）给出驱动轴→轮 = **2.27**：
            10 秒脉冲：Δinc = 1,550,254 ⇒ 23.65 驱动轴转 ÷ 数到的 10.4 轮转 = 2.27
          ⇒ 用 15 的代价是**实际车速变成指令的 6.6 倍**（"100 mm/s"实为 ≈640 mm/s），
            而且里程计偏小同样的倍数 —— 两者都由同一个数决定，所以一起错、一起对。

       ⚠️ 填的是**半径**不是直径：这两个数混了会让车速差 2 倍，且照样"能跑"。
       ⚠️ **电机→轮那个 15 在本层没有用处** —— 凡是要与驱动器换算的地方，
          用的都是驱动轴→轮。混用会让速度差 6.6 倍，而"看起来也能跑"。 */
    {
        amr_chassis_params_t p;

        p.wheel_radius = 100;
        p.track_width  = 785;
        p.gear_num     = 227u;      /* 驱动轴 → 轮（实测；**不是**铭牌的电机→轮 15） */
        p.gear_den     = 100u;
        p.measured     = true;

        amr_chassis_init();
        (void)amr_chassis_set_params(&p);
#if AMR_OTA_UPLOAD_INTEGRATION
        amr_ota_maintenance_board_init(&p,&amr_lift_config,&amr_rotate_config);
#endif
    }

    next = s_stack_pool;

    for (i = 0u; i < count; i++) {
        const amr_task_desc_t *d = &tbl[i];
        TaskFunction_t body;
        StackType_t   *stack;
        TaskHandle_t   handle;

        if (d->priority >= (uint32_t)configMAX_PRIORITIES) {
            return AMR_ERR_PARAM;
        }
        if (d->stack_words == 0u) {
            return AMR_ERR_PARAM;
        }

        /* 8 字节对齐：Cortex-M4 的 AAPCS 要求栈指针 8 字节对齐。
           StackType_t 是 4 字节，所以对齐到 2 个字的边界。 */
        if (((next - s_stack_pool) & 1u) != 0u) {
            next++;
        }
        stack = next;
        next += d->stack_words;

        if (next > (s_stack_pool + AMR_TASK_STACK_TOTAL_WORDS)) {
            /* 池不够 —— 意味着 AMR_TASK_STACK_TOTAL_WORDS 与表不一致。
               单测本应拦住这种情况，这里作为最后一道防线。 */
            return AMR_ERR_RANGE;
        }

        if (d->id == AMR_WD_SUPERVISOR) {
            body = amr_supervisor_task;
#ifdef AMR_ENABLE_MICROROS
        } else if (d->id == AMR_WD_MICROROS) {
            body = amr_microros_task;
#endif
        } else if (d->period_ms == 0u) {
            body = event_task_body;
        } else {
            body = periodic_task_body;
        }

        handle = xTaskCreateStatic(body,
                                   d->name,
                                   d->stack_words,
                                   (void *)d,
                                   d->priority,
                                   stack,
                                   &s_tcb[i]);
        if (handle == NULL) {
            return AMR_ERR_IO;
        }

        s_handle[i] = handle;
    }

    return AMR_OK;
}

/* ------------------------------------------------------------------ */
/* 栈高水位（二级监督）                                                */
/*                                                                     */
/* configCHECK_FOR_STACK_OVERFLOW 只在**溢出时**报警，而溢出已经是事故。 */
/* 高水位给出的是趋势：剩余量持续下降说明该任务栈开小了，               */
/* 能在溢出之前发现。                                                  */
/* ------------------------------------------------------------------ */

const char *amr_tasks_stack_report(void)
{
    static char buf[256];
    const amr_task_desc_t *tbl;
    size_t count;
    size_t i;
    int    used = 0;

    tbl = amr_task_table(&count);
    buf[0] = '\0';

    for (i = 0u; (i < count) && (i < (size_t)AMR_WD_COUNT); i++) {
        const amr_task_desc_t *d = &tbl[i];
        UBaseType_t left;
        int n;

        if (s_handle[i] == NULL) {
            continue;
        }

        /* uxTaskGetStackHighWaterMark 返回的是**历史最小剩余量**（单位字）。
           它比"当前剩余"更有价值：能抓住曾经出现过的瞬时深度。 */
        left = uxTaskGetStackHighWaterMark(s_handle[i]);

        n = snprintf(&buf[used], sizeof(buf) - (size_t)used,
                     "%s=%u/%u ", d->name, (unsigned)left,
                     (unsigned)d->stack_words);
        if (n <= 0) {
            break;
        }
        used += n;
        if ((size_t)used >= sizeof(buf)) {
            break;
        }
    }

    return buf;
}
bool amr_tasks_stack_min(uint8_t *task,uint32_t *bytes)
{
    if(task==NULL || bytes==NULL){return false;}
    size_t count=0;const amr_task_desc_t *table=amr_task_table(&count);
    *task=UINT8_MAX;*bytes=UINT32_MAX;bool complete=true;
    for(size_t i=0;i<count && i<AMR_WD_COUNT;i++){
        if(table[i].stack_words==0){continue;}
        if(s_handle[i]==NULL){complete=false;continue;}
        const uint32_t available=(uint32_t)uxTaskGetStackHighWaterMark(s_handle[i])*sizeof(StackType_t);
        if(available<*bytes){*bytes=available;*task=(uint8_t)table[i].id;}
    }
    return complete && *task!=UINT8_MAX;
}
