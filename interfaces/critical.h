/**
 * @file    critical.h
 * @brief   极短临界区抽象 —— 唯一允许出现的「屏蔽中断」入口。
 *
 * 为什么要抽象它（DEVELOPMENT_GUIDE.md 5.9「分层是为了可测试」）：
 *   快照层必须保护共享数据块，但目标端用 FreeRTOS 的临界区、主机端（PC 单测）
 *   没有 RTOS。把这一层抽出来，**同一份业务代码就能同时在两个平台编译运行**，
 *   于是 L3～L5 可以在 PC 上跑单测，不必等硬件。
 *
 * 实现由构建系统按目标选择：
 *   - 目标端：platform/critical_freertos.c  -> taskENTER_CRITICAL()
 *   - 主机端：tests/host/critical_host.c     -> 空实现（单线程）
 *
 * 使用规则：
 *   - 只允许包住**几十条指令**；内部禁止调用任何可能阻塞的 API；
 *   - 必须成对出现，任何返回路径都要经过 exit；
 *   - ISR 中**不可使用**（ISR 有自己的 FromISR 变体与优先级约束）。
 */
#ifndef AMR_CRITICAL_H
#define AMR_CRITICAL_H

#include <stdint.h>

/** @brief 进入临界区。可嵌套，但禁止滥用。 */
void amr_critical_enter(void);

/** @brief 退出临界区。 */
void amr_critical_exit(void);

#endif /* AMR_CRITICAL_H */
