/*
 * ⚠️ 本文件已被取代，请勿加入构建。
 * ---------------------------------------------------------------------------
 * 这里原先是从 ST 官方 stm32-mw-lwip 仓库取来的 LwIP 移植层，但它是**建立在
 * CMSIS-RTOS v2 之上**的（osMessageQueueNew / osSemaphoreNew / osThreadNew），
 * 存在三个与本项目约束冲突的问题：
 *
 *   1. 需要额外引入 CMSIS-FreeRTOS 包（约 3000 行）；
 *   2. 所有对象动态创建，架空 DEVELOPMENT_GUIDE.md 11.1
 *      「FreeRTOS 对象优先静态创建」这条约束；
 *   3. sys_arch_protect() 用互斥量而非临界区。
 *
 * 现行实现见：
 *      firmware/comm/lwip_port/sys_arch.c
 *      firmware/comm/lwip_port/arch/sys_arch.h
 *
 * 决策记录见 docs/reference-project-review.md 与 5.9 节。
 * 本文件刻意留空，仅作为「这里曾经有什么、为什么换掉」的路标。
 * 请不要把它加入任何 CMake 源文件列表。
 */
