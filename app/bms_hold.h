/**
 * @file bms_hold.h
 * @brief BMS供电保持回路：2026-10-26改用继电器COM-NC常闭触点。
 *
 * 电气关系（线圈一端+24V，另一端OUT00；控制GPIO为PF8）：
 *   OUT00关闭 / PF8低：线圈失电，COM-NC闭合，保持供电。
 *   OUT00开启 / PF8高：线圈吸合，COM-NC断开，请求关机。
 *
 * 上电初始化、正常运行、MCU复位和OTA期间使用关闭态；仅明确关机时开启。
 * engage/release描述供电保持回路是否闭合，不能解释为线圈是否吸合。
 * GPIO未初始化时为高阻；外部下拉及光耦/MOS关断使NC维持闭合。
 * Bootloader也必须保持PF8低或高阻，不能将其拉高。
 *
 * 这是保持供电优先方案：MCU复位/失效不再自动断总电，运动保护仍独立。
 * 线圈掉电后NC会重新闭合，最终是否保持关机须验证实际BMS启动回路。
 * 本模块不初始化GPIO；调用前由main完成amr_safety_io_init。
 */
#ifndef AMR_BMS_HOLD_H
#define AMR_BMS_HOLD_H
#include "amr_types.h"

/** 确认供电保持：写OUT00=false。上电调用，重复调用幂等。 */
amr_rc_t amr_bms_hold_engage(void);
/** 撤销供电保持/请求关机：写OUT00=true，线圈吸合断开NC。
 * 长按关机流程调用；具体掉电延时及保持关机效果由电池与接线决定。
 */
amr_rc_t amr_bms_hold_release(void);
/** 软件最后成功设置的是供电保持态；不是触点或线圈实物反馈。 */
bool amr_bms_hold_is_engaged(void);
/** 软件确认保持的启动时刻(ms)，未确认/已撤销时为UINT32_MAX。
 * 保留原诊断接口；不再表示继电器吸合耗时或2秒开机窗口预算。
 */
uint32_t amr_bms_hold_delay_ms(void);
#endif
