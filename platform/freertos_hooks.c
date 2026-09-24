/**
 * @file    freertos_hooks.c
 * @brief   FreeRTOS 回调与静态内存供给 —— 内核异常的统一落点。
 *
 * 设计原则（DEVELOPMENT_GUIDE.md 6 章「三级看门狗」）：
 *
 *   这些回调**不停在死循环里等复位**，而是：
 *       ① 把现场锁存到一个全局结构体（调试器可直接读，掉电前可回读）
 *       ② 尝试把系统推向安全侧
 *       ③ 进入受控的停机循环，**让看门狗来收尾**
 *
 *   为什么不让它们自己复位：复位应该只有一个权威出口（watchdog_service），
 *   这样"为什么复位"才有唯一的答案可查。
 *
 * ⚠️ P2 阶段 IWDG 尚未启用，所以此刻 ③ 的循环会真的卡住。
 *    这是预期的：宁可卡住被抓到，也不要静默带病继续跑。
 */

#include "FreeRTOS.h"
#include "task.h"

#include "stm32f4xx_hal.h"

#include <string.h>

/**
 * @brief tick hook —— 只做一件事：喂 HAL 的时基。
 *
 * FreeRTOS 独占 SysTick，HAL 的 uwTick 若不递增，所有带 timeout 的
 * 轮询式 HAL 函数（HAL_UART_Transmit / HAL_ETH_* 等）超时都不会触发，
 * 出错时变成死等。这里补上，避免为非阻塞接口额外占一个定时器。
 *
 * 运行在 SysTick 中断上下文，必须极短 —— 只做一次自增。
 */
void vApplicationTickHook(void)
{
    HAL_IncTick();
}

/**
 * @brief 接管 HAL 的时基初始化，阻止它去配置 SysTick。
 *
 * HAL_Init() 内部会调用本函数，默认实现会把 SysTick 配成 HAL 的 1 ms 时基，
 * 并把 SysTick 优先级设成 TICK_INT_PRIORITY（通常是最高）。而 SysTick 是
 * **FreeRTOS 的调度心脏**，必须由内核独占、且优先级最低
 * （configKERNEL_INTERRUPT_PRIORITY）。
 *
 * 两边都配的结果是隐蔽故障：可能表现为调度抖动，也可能表现为某些时刻
 * 优先级违例断言。这里的做法是让 HAL 彻底不要碰 SysTick ——
 * uwTick 由上面的 vApplicationTickHook() 递增，功能不受影响。
 */
HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
    (void)TickPriority;
    return HAL_OK;
}

/* ------------------------------------------------------------------ */
/* 故障锁存                                                            */
/* ------------------------------------------------------------------ */

typedef enum {
    AMR_RTOS_FAULT_NONE = 0,
    AMR_RTOS_FAULT_ASSERT,           /**< configASSERT 失败            */
    AMR_RTOS_FAULT_STACK_OVERFLOW,   /**< 任务栈溢出                   */
    AMR_RTOS_FAULT_MALLOC_FAILED,    /**< heap_4 耗尽                  */
    AMR_RTOS_FAULT_LIBC_EXIT         /**< newlib 调了 exit()/abort()   */
} amr_rtos_fault_kind_t;

/**
 * @brief 内核异常现场。
 *
 * 刻意声明为**非 static 全局变量**：崩溃后接调试器可以直接读它，
 * 或者在复位前由存储服务回写到 EEPROM 供事后分析。
 */
volatile struct {
    amr_rtos_fault_kind_t kind;
    const char           *file;      /**< 仅 assert 有效 */
    int                   line;      /**< 仅 assert 有效 */
    char                  task_name[configMAX_TASK_NAME_LEN];
    uint32_t              count;     /**< 累计次数，>1 说明反复触发 */
    uint32_t              free_heap; /**< 触发时的剩余堆，判断是否内存问题 */
} g_amr_rtos_fault;

/* 弱符号：平台层将来可以覆盖，用于"进入安全态"（切输出、抱闸） */
__attribute__((weak)) void amr_platform_enter_safe(void)
{
}

/**
 * @brief 统一的"进入安全态并停机"流程。
 *
 * 顺序刻意如此：**先动作、后记录**。记录失败不能影响安全动作已经完成。
 *
 * noreturn 不只是注释作用：它让 GCC 知道调用点之后不可达，
 * 于是 _exit()、各 Hook 末尾都不需要再补一句无意义的 return，
 * 也不会被 -Werror 判成 "'noreturn' function does return"。
 */
static void __attribute__((noreturn))
amr_rtos_fatal(amr_rtos_fault_kind_t kind,
               const char *file, int line,
               const char *task_name)
{
    g_amr_rtos_fault.count++;

    if (kind == AMR_RTOS_FAULT_ASSERT) {
        g_amr_rtos_fault.kind = kind;
        g_amr_rtos_fault.file = file;
        g_amr_rtos_fault.line = line;
    } else if (g_amr_rtos_fault.kind == AMR_RTOS_FAULT_NONE) {
        /* 首次故障优先保留，避免后续级联错误覆盖掉根因 */
        g_amr_rtos_fault.kind = kind;
    }

    if (task_name != NULL) {
        strncpy((char *)g_amr_rtos_fault.task_name, task_name,
                configMAX_TASK_NAME_LEN - 1);
        g_amr_rtos_fault.task_name[configMAX_TASK_NAME_LEN - 1] = '\0';
    }

    g_amr_rtos_fault.free_heap = (uint32_t)xPortGetFreeHeapSize();

    /* ① 安全动作 */
    amr_platform_enter_safe();

    /* ② 停机，等看门狗复位。
          关中断是为了避免在已知损坏的状态下继续被中断打扰；
          但**安全相关中断不受影响** —— 它们由硬件硬接点直接驱动，
          不依赖 CPU 中断响应。 */
    taskDISABLE_INTERRUPTS();
    for (;;) {
        /* 等待 IWDG 复位（P3 启用）*/
    }
}

/* ------------------------------------------------------------------ */
/* 内核回调                                                            */
/* ------------------------------------------------------------------ */

/**
 * @brief configASSERT 的实现（见 config/FreeRTOSConfig.h）。
 *
 * 覆盖了内核自身的参数校验，例如非法的 FromISR 优先级、队列满、
 * 空指针等编程错误。触发即代表代码有缺陷，不该在生产环境出现。
 */
void amr_freertos_assert_failed(const char *file, int line)
{
    amr_rtos_fatal(AMR_RTOS_FAULT_ASSERT, file, line, NULL);
}

/**
 * @brief newlib 的退出出口（见 platform/syscalls.c 的 _exit）。
 *
 * abort() / exit() 在裸机上没有"退出"可言。若落到 libnosys 的默认实现，
 * 会停在死循环里且拿不到任何信息；这里转交统一故障入口，把状态码留下。
 */
void amr_exit_trap(int status) __attribute__((noreturn));

void amr_exit_trap(int status)
{
    amr_rtos_fatal(AMR_RTOS_FAULT_LIBC_EXIT, "exit()", status, NULL);
}

/**
 * @brief LwIP 的断言出口（见 comm/lwip_port/arch/cc.h）。
 *
 * 转到这里而不是用 LwIP 默认的 abort()：abort 在 newlib-nano 上会走
 * semihosting 或死循环，行为不确定，而且丢掉文件名与行号。
 */
void amr_lwip_assert(const char *msg, const char *file, int line)
{
    (void)msg;
    amr_rtos_fatal(AMR_RTOS_FAULT_ASSERT, file, line, NULL);
}

/**
 * @brief 任务栈溢出（configCHECK_FOR_STACK_OVERFLOW = 2）。
 *
 * 方法 2 在任务切换时检查栈末尾的已知图案，因此**只能在切换时发现**，
 * 也就是"已经溢出过一次"才会被捕获。所以它是一道兜底，不能替代
 * 编译期的栈用量分析（-fstack-usage 生成的 .su 文件）。
 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    amr_rtos_fatal(AMR_RTOS_FAULT_STACK_OVERFLOW, NULL, 0, pcTaskName);
}

/**
 * @brief heap_4 耗尽。
 *
 * 即使我们的任务是静态创建的，队列/互斥量/LwIP 对象仍从 heap_4 取内存。
 * 这里触发说明 configTOTAL_HEAP_SIZE 估小了，必须调大 —— 而不是
 * 让调用方拿到 NULL 后继续跑。
 */
void vApplicationMallocFailedHook(void)
{
    amr_rtos_fatal(AMR_RTOS_FAULT_MALLOC_FAILED, NULL, 0, NULL);
}

/* ------------------------------------------------------------------ */
/* 静态内存供给                                                        */
/*                                                                     */
/* configSUPPORT_STATIC_ALLOCATION = 1 时，空闲任务与定时器服务任务的  */
/* 内存必须由应用提供（内核不再自己分配）。这是 11.1「对象优先静态    */
/* 创建」的落地代价：多写两个函数，换来启动后不再申请堆。              */
/* ------------------------------------------------------------------ */

void vApplicationGetIdleTaskMemory(StaticTask_t **ppxIdleTaskTCBBuffer,
                                   StackType_t  **ppxIdleTaskStackBuffer,
                                   configSTACK_DEPTH_TYPE *pulIdleTaskStackSize)
{
    static StaticTask_t idle_tcb;
    static StackType_t  idle_stack[configMINIMAL_STACK_SIZE];

    *ppxIdleTaskTCBBuffer   = &idle_tcb;
    *ppxIdleTaskStackBuffer = idle_stack;
    *pulIdleTaskStackSize   = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory(StaticTask_t **ppxTimerTaskTCBBuffer,
                                    StackType_t  **ppxTimerTaskStackBuffer,
                                    configSTACK_DEPTH_TYPE *pulTimerTaskStackSize)
{
    static StaticTask_t timer_tcb;
    static StackType_t  timer_stack[configTIMER_TASK_STACK_DEPTH];

    *ppxTimerTaskTCBBuffer   = &timer_tcb;
    *ppxTimerTaskStackBuffer = timer_stack;
    *pulTimerTaskStackSize   = configTIMER_TASK_STACK_DEPTH;
}
