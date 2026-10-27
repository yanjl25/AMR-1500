/*
 * FreeRTOSConfig.h —— AMR 驱动板固件
 * ---------------------------------------------------------------------------
 * 目标：STM32F407ZET6，Cortex-M4F @ 168 MHz，1 ms tick。
 *
 * 本文件与硬石示例的差异都是**有理由的**，改动点用 [AMR] 标注：
 *
 *   [AMR-1] configSUPPORT_STATIC_ALLOCATION  0 -> 1
 *           11.1 规定「FreeRTOS 对象优先静态创建」，禁止运行期动态内存。
 *   [AMR-2] configMAX_PRIORITIES              7 -> 8
 *           第 6 章有 10 个任务，映射到 8 档（最低两档共用），留一档余量。
 *   [AMR-3] configCHECK_FOR_STACK_OVERFLOW      -> 2
 *           第 6 章明确要求。方法 2 会填图案并逐个检查，比方法 1 可靠。
 *   [AMR-4] configUSE_MALLOC_FAILED_HOOK        -> 1
 *           即使有静态分配兜底，也要让堆耗尽可见，而不是静默返回 NULL。
 *   [AMR-5] 运行时间统计                        -> 开
 *           第 6 章要求；用 DWT 周期计数器，不占用任何外设定时器。
 *   [AMR-6] configTOTAL_HEAP_SIZE     15360 -> 8192
 *           任务/栈一律静态分配，堆只留给队列、互斥量等小对象（见 5.8 预算）。
 *
 * ⚠️ 一个极易踩的坑：FreeRTOS 的栈深度单位是**字（word = 4 字节）不是字节**。
 *    5.7 要求 micro-ROS 任务栈 ≥ 10 KB，也就是 xTaskCreate 的 usStackDepth
 *    要传 2560（2560 字 = 10240 字节）；若照字面写 10240，会用掉 40 KB，
 *    直接吃光 RAM。
 *
 *    注：本注释刻意不写嵌套的块注释符 —— C 的注释不嵌套，
 *    内层 "斜杠星号" 会提前终止外层注释，把后面的中文变成代码。
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

#include <stdint.h>
extern uint32_t SystemCoreClock;

/* ------------------------------------------------------------------ */
/* 调度器                                                              */
/* ------------------------------------------------------------------ */

#define configUSE_PREEMPTION                    1
#define configUSE_PORT_OPTIMISED_TASK_SELECTION 1   /* CM4F 用 CLZ 指令 */
#define configUSE_TICKLESS_IDLE                 0   /* 常电设备，不需要低功耗休眠 */
#define configCPU_CLOCK_HZ                      ( SystemCoreClock )
#define configTICK_RATE_HZ                      ( ( TickType_t ) 1000 )   /* 1 ms */

/* [AMR-2] */
#define configMAX_PRIORITIES                    ( 8 )
#define configMINIMAL_STACK_SIZE                ( ( uint16_t ) 128 )      /* 空闲任务，512 B */

/* ------------------------------------------------------------------ */
/* 内存分配                                                            */
/* ------------------------------------------------------------------ */

/* [AMR-1] */
#define configSUPPORT_STATIC_ALLOCATION         1
#define configSUPPORT_DYNAMIC_ALLOCATION        1

/* [AMR-6]：任务栈与 TCB 静态分配；堆服务 LwIP 内核对象和 micro-ROS 初始化。 */
#ifdef AMR_ENABLE_MICROROS
/* The ROS allocator shares FreeRTOS heap_4 with LwIP. Keep CPU-only heap
 * storage in CCM, leaving DMA-reachable SRAM for ETH and RMW static pools. */
#define configTOTAL_HEAP_SIZE                   ( ( size_t ) ( 16 * 1024 ) )
#define configAPPLICATION_ALLOCATED_HEAP        1
#else
#define configTOTAL_HEAP_SIZE                   ( ( size_t ) ( 8 * 1024 ) )
#define configAPPLICATION_ALLOCATED_HEAP        0
#endif

/* [AMR-4] */
#define configUSE_MALLOC_FAILED_HOOK            1

/* [AMR-3]：方法 2 —— 任务创建时用已知图案填充栈，切换时检查末尾 */
#define configCHECK_FOR_STACK_OVERFLOW          2

/* ------------------------------------------------------------------ */
/* 钩子函数                                                            */
/* ------------------------------------------------------------------ */

#define configUSE_IDLE_HOOK                     0

/* 定期采样 DWT，防止长时间无 HAL 调用时漏掉周期计数回绕。
 * HAL_GetTick 自行推进，启动阶段不依赖 tick hook。 */
#define configUSE_TICK_HOOK                     1
#define configUSE_DAEMON_TASK_STARTUP_HOOK      0

/* ------------------------------------------------------------------ */
/* 中断向量映射（关键，漏了会重复定义或跑飞）                          */
/*                                                                     */
/* ST 的 GCC 启动文件里向量表条目叫 SVC_Handler / PendSV_Handler /      */
/* SysTick_Handler；而 FreeRTOS 的 port.c 里叫 vPortSVCHandler 等。     */
/* 用这三个宏把两边接上，port.c 就直接定义成启动文件认识的名字，         */
/* 既不用改启动文件，也不会出现两个同名符号。                          */
/*                                                                     */
/* 因此 platform/stm32f4xx_it.c 里**不得**再定义这三个函数。            */
/* ------------------------------------------------------------------ */
#define vPortSVCHandler                         SVC_Handler
#define xPortPendSVHandler                      PendSV_Handler
#define xPortSysTickHandler                     SysTick_Handler

/* ------------------------------------------------------------------ */
/* 同步与通信对象                                                      */
/* ------------------------------------------------------------------ */

#define configUSE_MUTEXES                       1
#define configUSE_RECURSIVE_MUTEXES             0   /* 禁止递归，11.1 同样禁止递归 */
#define configUSE_COUNTING_SEMAPHORES           1
#define configUSE_TASK_NOTIFICATIONS            1   /* ISR 通知任务的首选手段 */
#define configUSE_QUEUE_SETS                    0
#define configUSE_TIME_SLICING                  1
#define configUSE_NEWLIB_REENTRANT              0   /* 见下方「打印约定」 */

#define configQUEUE_REGISTRY_SIZE               8   /* 调试器里能按名字看队列 */

/*
 * 打印约定（因为 configUSE_NEWLIB_REENTRANT = 0）：
 *   newlib 的 _impure_ptr 全局共享，**多任务并发 printf 不安全**。
 *   规定：调试打印只允许从以下位置输出 ——
 *     1. DiagnosisTask（心跳与统计，唯一的常规输出点）
 *     2. MicroRosTask（协议层告警，见 DEVELOPMENT_GUIDE.md 13 章 M2）
 *     3. SupervisorTask 的看门狗超期告警（**已限流到 1 Hz**）
 *   第 3 条是刻意开的例外：它是一级看门狗唯一的现场线索，丢不起；
 *   限流是必须的 —— 不限流时告警本身的耗时会把任务周期拖长，
 *   反而加速复位，变成自我实现的预言。
 *
 *   其他任务不得直接 printf，需要输出时投递到日志环形缓冲。
 *   打开 NEWLIB_REENTRANT 每个任务要多花约 200 B，10 个任务约 2 KB，
 *   在当前 RAM 预算下不划算。
 */

/* ------------------------------------------------------------------ */
/* 软件定时器                                                          */
/*                                                                     */
/* [AMR-11] configUSE_TIMERS  1 -> 0                                    */
/*   全项目自研代码里没有任何 xTimer* 调用（已核实），LwIP 的 sys_timeout  */
/*   也走自己的线程而非 FreeRTOS 定时器。开着它有两个代价：              */
/*                                                                     */
/*     1. 白占 1 KB 栈（定时器任务）+ 一条 10 项的队列；                 */
/*     2. ⚠️ 更严重的是**优先级**。CubeMX 模板默认写                   */
/*        configTIMER_TASK_PRIORITY = configMAX_PRIORITIES - 1，        */
/*        在本项目即 7 —— 与 SafetyTask 同级，高于所有控制任务。        */
/*        定时器服务任务只要被一次回调或队满拖住，1 ms 安全环就被挡住。   */
/*        安全机制不应该跑在比它要保护的对象更高的优先级上。             */
/*                                                                     */
/*   将来若确实需要软件定时器：重新打开时**必须**把优先级设到 2 或更低    */
/*   （低于所有周期性控制任务），不要沿用 configMAX_PRIORITIES - 1。     */
/* ------------------------------------------------------------------ */

#define configUSE_TIMERS                        0
#define configTIMER_QUEUE_LENGTH                10
#define configTIMER_TASK_STACK_DEPTH            ( ( uint16_t ) 256 )   /* 1 KB，保留以备启用 */

/* ------------------------------------------------------------------ */
/* 运行时间统计 [AMR-5]：用 DWT 周期计数器，零外设占用                   */
/* ------------------------------------------------------------------ */

#define configGENERATE_RUN_TIME_STATS           1
#define configUSE_TRACE_FACILITY                1
#define configUSE_STATS_FORMATTING_FUNCTIONS    1   /* vTaskGetRunTimeStats() 需要；量产可关以省 Flash */

#define configRUN_TIME_COUNTER_TYPE             uint32_t
#define portCONFIGURE_TIMER_FOR_RUN_TIME_STATS() amr_runtime_stats_init()
#define portGET_RUN_TIME_COUNTER_VALUE()         amr_runtime_stats_get()

/*
 * DWT->CYCCNT 是 32 位、按 CPU 周期计数，168 MHz 下约 **25.6 秒回绕一次**。
 * 用途限制：只适合看「各任务相对占比」这类短周期统计。
 * 若将来需要长时间绝对累计，改为用 TIM7 做 10 kHz 计数源（可用 429 秒）。
 * 实现见 platform/freertos_stats.c。
 */
void     amr_runtime_stats_init(void);
uint32_t amr_runtime_stats_get(void);

/* ------------------------------------------------------------------ */
/* 断言与故障可见性                                                    */
/* ------------------------------------------------------------------ */

#define configASSERT( x )                                                       \
    do {                                                                        \
        if ( ( x ) == 0 ) {                                                     \
            amr_freertos_assert_failed( ( const char * ) __FILE__, __LINE__ );   \
        }                                                                       \
    } while ( 0 )
void amr_freertos_assert_failed(const char *file, int line);
/* 断言处不停在死循环里等复位：先锁存，再让看门狗收尾（见 6 章三级看门狗） */

/* ------------------------------------------------------------------ */
/* 中断优先级                                                          */
/* ------------------------------------------------------------------ */

#define configPRIO_BITS                         4
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY        15
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY    5

#define configKERNEL_INTERRUPT_PRIORITY \
    ( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
    ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )

/*
 * ⚠️ 以太网中断的抢占优先级必须 **数值 ≥ 5**（即不低于 configMAX_SYSCALL_*），
 *    否则 LwIP 的 FromISR 调用会破坏内核。ADR-0001 C4 与 9.6 都要求实测确认。
 *    安全相关的中断（急停输入）不受此限，它不调用任何 FreeRTOS API。
 */

/* ------------------------------------------------------------------ */
/* 可选 API                                                            */
/* ------------------------------------------------------------------ */

#define INCLUDE_vTaskPrioritySet               1
#define INCLUDE_uxTaskPriorityGet              1
#define INCLUDE_vTaskDelete                    1
#define INCLUDE_vTaskSuspend                   1
#define INCLUDE_vTaskDelayUntil                1   /* 6 章要求周期任务用它 */
#define INCLUDE_vTaskDelay                     1
#define INCLUDE_xTaskGetSchedulerState         1
#define INCLUDE_xTaskGetCurrentTaskHandle      1
#define INCLUDE_uxTaskGetStackHighWaterMark    1   /* 6 章要求监控栈水位 */
#define INCLUDE_xTaskGetIdleTaskHandle         1
#define INCLUDE_eTaskGetState                  1
#define INCLUDE_xTimerPendFunctionCall         0   /* [AMR-11] 与 configUSE_TIMERS=0 一致，否则 timers.c 直接 #error */
#define INCLUDE_xTaskAbortDelay                1
#define INCLUDE_xTaskGetHandle                 1

#define configMAX_TASK_NAME_LEN                 ( 16 )
#define configUSE_16_BIT_TICKS                  0

#endif /* FREERTOS_CONFIG_H */
