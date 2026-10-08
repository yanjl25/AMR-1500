/**
 * @file    status_led.h
 * @brief   板载 LED 的**硬件边界契约**（系统运行指示）。
 *
 * 分层：interfaces/（L0）。目标是**目标端专属**，实现在
 *       drivers/status_led/status_led.c；主机单测不编译它。
 *
 * ===========================================================================
 * 只做"亮 / 灭 / 翻转"，不做"什么状态该亮"的判断
 * ===========================================================================
 *
 * 与 safety_io 同一条原则：**语义留在上层**。
 *   · 驱动不认识"心跳""故障"这些概念
 *   · 上电早期由 app/main.c 点灯示意"还在初始化"
 *   · 跑起来之后由 app/tasks.c 的 DiagnosisTask 接管
 *
 * 正逻辑：**高电平点亮**（LED 阳极经 1K 电阻接 MCU 引脚，阴极接 GND）。
 *
 * ===========================================================================
 * PA0 / PA3 与 PUL 脉冲输出端共用引脚 —— 已实测无影响（硬石手册 2.14.1）
 * ===========================================================================
 *
 * 手册提醒这两个脚与 PUL 输出端共用。上板实测：D7 蓝灯亮度正常 ⇒ PUL
 * 驱动级没有分走 LED 电流；且本板电机走 CANopen，**PUL 端子没接线** ⇒
 * 点灯时端子即使有信号也没有下游。**结论：保持现状，无需处理。**
 *
 * ⚠️ **LED 是 PCB 走线焊在 PA0/PA3 上的，不是跳线。**
 * ⇒ 将来若真要启用脉冲输出，冲突**只能在硬件上解决**（把 LED 挪到别的
 *   空脚）。**改 status_led.c 的引脚表不会生效，只会让灯不亮。**
 */
#ifndef AMR_STATUS_LED_H
#define AMR_STATUS_LED_H

#include "amr_types.h"

/** 板载 LED。顺序即位序，新增时追加在 AMR_LED_COUNT 之前。 */
typedef enum {
    AMR_LED_BLUE = 0,   /**< D7，PA0 */
    AMR_LED_RED,        /**< D8，PA3 */
    AMR_LED_COUNT
} amr_led_t;

/**
 * @brief 初始化 GPIO，**并把两个灯熄灭**。
 *
 * 配置成输出之前先把电平写低：上电到此处之间引脚是高阻的，
 * 不能让它有机会闪一下（与 safety_io 同一考虑）。
 *
 * @return AMR_OK
 */
amr_rc_t amr_status_led_init(void);

/**
 * @brief 点亮 / 熄灭指定 LED。
 *
 * @param on true = 亮（引脚输出高）
 * @return AMR_OK / AMR_ERR_PARAM（枚举越界）
 */
amr_rc_t amr_status_led_set(amr_led_t led, bool on);

/**
 * @brief 翻转指定 LED。
 * @return AMR_OK / AMR_ERR_PARAM（枚举越界）
 */
amr_rc_t amr_status_led_toggle(amr_led_t led);

#endif /* AMR_STATUS_LED_H */
