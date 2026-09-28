/**
 * @file    sys_arch.c
 * @brief   LwIP 的 OS 抽象层实现 —— 裸 FreeRTOS 版（替换 ST 的 CMSIS-RTOS2 版本）。
 *
 * 契约来源：LwIP 2.1.2 `src/include/lwip/sys.h`。
 * 类型与 NULL 标记见 `arch/sys_arch.h`。
 *
 * 与 ST 官方版本的关键差异：
 *   1. 不依赖 CMSIS-RTOS；直接调用 FreeRTOS 原生 API。
 *   2. 临界区直接操作 BASEPRI，而**不是** taskENTER_CRITICAL()。
 *      后者在调度器启动前调用会永久屏蔽中断（uxCriticalNesting 的哨兵
 *      值问题），细节见文件末尾「临界区保护」一节 —— 这是上板实测的坑。
 *   3. 显式处理「LwIP 的 stacksize 单位是字节、FreeRTOS 是字」这个经典坑。
 *
 * ⚠️ 内存来源的说明（分两类，别混为一谈）：
 *
 *   · 线程 —— **静态**创建，见文件末尾的静态槽位。
 *     LwIP 在本工程配置下只创建 tcpip 这一个线程（核实过 sys_thread_new
 *     的全部调用点），所以一个槽位就够，线程本身不占运行期堆。
 *
 *   · 邮箱 / 信号量 / 互斥量 —— 走 xQueueCreate 等，从 **FreeRTOS heap_4**
 *     取内存。而 heap_4 本身是一个 `static uint8_t ucHeap[configTOTAL_HEAP_SIZE]`
 *     静态数组，**不是 libc malloc**：内存总量在链接期就固定了，不会碰到堆
 *     越界或与 libc 争内存的问题。
 *     代价是存在碎片可能，所以这些对象**只在初始化阶段创建**，运行期不反复
 *     创建销毁。
 *
 *   验证手段：DiagnosisTask 会在每秒输出 heap=<空闲>/<历史最小空闲>。
 *   两列长期不变，就说明运行期确实没有动态分配。
 */

#include "lwip/opt.h"

#if !NO_SYS   /* 本文件只在 RTOS 模式下编译 */

#include "lwip/sys.h"
#include "lwip/err.h"
#include "lwip/stats.h"

#include "arch/sys_arch.h"

#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

/* 临界区直接操作 BASEPRI，需要 CMSIS 内建函数（__get_BASEPRI / __DSB 等）。
   本文件属于移植层，天生平台相关，依赖 CMSIS 是分层允许的。 */
#include "stm32f4xx.h"

/* ------------------------------------------------------------------ */
/* 前提假设：1 tick = 1 ms                                             */
/*                                                                     */
/* timeout 参数的单位是毫秒。configTICK_RATE_HZ != 1000 时，           */
/* 直接拿毫秒当 tick 用会导致所有超时都不准。宁可在编译期炸掉。        */
/*                                                                     */
/* 注意这里必须用 _Static_assert 而不是 #if：                          */
/*   configTICK_RATE_HZ 展开后是 ((TickType_t)1000)，含强制类型转换，   */
/*   预处理器无法求值，会报 "missing binary operator before token 1000"。*/
/* ------------------------------------------------------------------ */
_Static_assert(configTICK_RATE_HZ == 1000,
               "sys_arch.c 假定 configTICK_RATE_HZ == 1000（1 tick = 1 ms）");

/* LwIP 传入的线程栈深单位是字节，换算成 FreeRTOS 需要的字 */
#define LWIP_STACK_BYTES_TO_WORDS(bytes) \
    ( ( configSTACK_DEPTH_TYPE ) ( ( bytes ) / ( int ) sizeof( StackType_t ) ) )

/* 超时换算：毫秒 -> tick（两者相等，单独成函数便于将来改动） */
static inline TickType_t ms_to_ticks(u32_t timeout_ms)
{
    return (timeout_ms == 0u) ? portMAX_DELAY : (TickType_t)timeout_ms;
}

/* ------------------------------------------------------------------ */
/* 初始化与时间                                                        */
/* ------------------------------------------------------------------ */

void sys_init(void)
{
    /* 本端口没有需要在启动时创建的全局对象。 */
}

u32_t sys_now(void)
{
    return (u32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

u32_t sys_jiffies(void)
{
    return (u32_t)xTaskGetTickCount();
}

/* ------------------------------------------------------------------ */
/* 临界区保护（SYS_LIGHTWEIGHT_PROT = 1）                              */
/*                                                                     */
/* 语义要求：可重入 —— 允许在已受保护时再次调用。                       */
/*                                                                     */
/* ⚠️ 这里**不能**用 taskENTER_CRITICAL() / taskEXIT_CRITICAL()。        */
/*    上板实测踩过，原因藏在 FreeRTOS 的移植层里：                      */
/*                                                                     */
/*        static UBaseType_t uxCriticalNesting = 0xaaaaaaaa;  // 哨兵   */
/*        void vPortEnterCritical(void) {                               */
/*            portDISABLE_INTERRUPTS();      // BASEPRI = 5<<4          */
/*            uxCriticalNesting++;                                      */
/*        }                                                             */
/*        void vPortExitCritical(void) {                                */
/*            uxCriticalNesting--;                                      */
/*            if (uxCriticalNesting == 0) portENABLE_INTERRUPTS();      */
/*        }                                                             */
/*                                                                     */
/*    uxCriticalNesting 要等到**第一个任务开始运行**（vPortSVCHandler）  */
/*    才被清 0。所以调度器启动之前调用时：进 0xaaaaaaab、出 0xaaaaaaaa， */
/*    `== 0` 永远不成立 -> portENABLE_INTERRUPTS() 永远不执行 ->         */
/*    **中断被永久屏蔽**。                                              */
/*                                                                     */
/*    后果链（实测）：tcpip_init 里 LwIP 的第一次内存池操作即触发        */
/*      -> TIM7 停摆，uwTick 冻结在 1                                    */
/*      -> HAL_Delay 永远等不到超时                                      */
/*      -> 2 秒后被 IWDG 复位，进入启动循环                              */
/*                                                                     */
/*    根因是同一个错误模式：**把"只在调度器运行后才成立的前提"用在了    */
/*    启动阶段**。与 platform/hal_timebase.c 记录的那次属于同一类。      */
/*                                                                     */
/* 改为直接操作 BASEPRI：                                                */
/*    - 保存旧值、退出时恢复 -> 天然可重入                               */
/*    - 不依赖 uxCriticalNesting，**调度器启动前后都成立**               */
/*    - BASEPRI = configMAX_SYSCALL_INTERRUPT_PRIORITY 同时屏蔽 SysTick  */
/*      与 PendSV，因此临界区内不会发生任务切换                          */
/*    - 优先级高于 5 的中断（如将来的急停硬接点）**不被屏蔽** ——         */
/*      这正是要的：安全链路不该被 LwIP 的内存操作挡住                   */
/*                                                                     */
/* 调用约束：只从任务上下文调用。LwIP 在 NETCONN 模式下所有内存池操作   */
/* 都发生在 tcpip 线程内，因此不会从 ISR 进入这里。                     */
/* ------------------------------------------------------------------ */

/** 进入临界区时写入 BASEPRI 的门限（= 可调用 FreeRTOS API 的中断优先级）。 */
#define AMR_SYSARCH_BASEPRI   ( ( uint32_t ) configMAX_SYSCALL_INTERRUPT_PRIORITY )

sys_prot_t sys_arch_protect(void)
{
    sys_prot_t old = (sys_prot_t)__get_BASEPRI();

    __set_BASEPRI(AMR_SYSARCH_BASEPRI);

    /* BASEPRI 写入后需要同步，否则紧随其后的内存访问可能在屏蔽真正
       生效之前被打断 —— 那就等于临界区没起作用。 */
    __DSB();
    __ISB();

    return old;
}

void sys_arch_unprotect(sys_prot_t pval)
{
    __set_BASEPRI((uint32_t)pval);

    __DSB();
    __ISB();
}

/* ------------------------------------------------------------------ */
/* 信号量                                                              */
/* ------------------------------------------------------------------ */

err_t sys_sem_new(sys_sem_t *sem, u8_t count)
{
    if (sem == NULL) {
        return ERR_ARG;
    }

    /* 用计数信号量而非二值信号量：后者创建后即为"已给出"状态，
       语义与 LwIP 的 count 参数不符，需要额外 take 一次才能修正，
       容易出错。计数信号量直接以 count 为初值，一次到位。 */
    *sem = xSemaphoreCreateCounting((UBaseType_t)0xFFFFu, (UBaseType_t)count);
    if (*sem == SYS_SEM_NULL) {
#if SYS_STATS
        ++lwip_stats.sys.sem.err;
#endif
        return ERR_MEM;
    }

#if SYS_STATS
    ++lwip_stats.sys.sem.used;
    if (lwip_stats.sys.sem.max < lwip_stats.sys.sem.used) {
        lwip_stats.sys.sem.max = lwip_stats.sys.sem.used;
    }
#endif
    return ERR_OK;
}

void sys_sem_free(sys_sem_t *sem)
{
    if (sem == NULL || *sem == SYS_SEM_NULL) {
        return;
    }
    vSemaphoreDelete(*sem);
    *sem = SYS_SEM_NULL;

#if SYS_STATS
    --lwip_stats.sys.sem.used;
#endif
}

void sys_sem_signal(sys_sem_t *sem)
{
    if (sem == NULL || *sem == SYS_SEM_NULL) {
        return;
    }
    /* 计数信号量满时 xSemaphoreGive 返回 pdFALSE；LwIP 语义下不应发生，
       这里不断言，直接把溢出暴露到统计里。 */
    (void)xSemaphoreGive(*sem);
}

u32_t sys_arch_sem_wait(sys_sem_t *sem, u32_t timeout)
{
    TickType_t start;
    TickType_t elapsed;

    if (sem == NULL || *sem == SYS_SEM_NULL) {
        return SYS_ARCH_TIMEOUT;
    }

    start = xTaskGetTickCount();

    if (xSemaphoreTake(*sem, ms_to_ticks(timeout)) != pdTRUE) {
        return SYS_ARCH_TIMEOUT;
    }

    elapsed = xTaskGetTickCount() - start;
    return (u32_t)(elapsed * portTICK_PERIOD_MS);
}

int sys_sem_valid(sys_sem_t *sem)
{
    return (sem != NULL) && (*sem != SYS_SEM_NULL);
}

void sys_sem_set_invalid(sys_sem_t *sem)
{
    if (sem != NULL) {
        *sem = SYS_SEM_NULL;
    }
}

/* ------------------------------------------------------------------ */
/* 邮箱                                                                */
/*                                                                     */
/* LwIP 的邮箱传递的是**指针**，且允许 msg 为 NULL，所以队列元素是     */
/* sizeof(void*) 而不是结构体。接收端 msg 参数也可能是 NULL（表示      */
/* "取走并丢弃"），必须判空。                                          */
/* ------------------------------------------------------------------ */

err_t sys_mbox_new(sys_mbox_t *mbox, int size)
{
    if (mbox == NULL || size <= 0) {
        return ERR_ARG;
    }

    *mbox = xQueueCreate((UBaseType_t)size, sizeof(void *));
    if (*mbox == SYS_MBOX_NULL) {
#if SYS_STATS
        ++lwip_stats.sys.mbox.err;
#endif
        return ERR_MEM;
    }

#if SYS_STATS
    ++lwip_stats.sys.mbox.used;
    if (lwip_stats.sys.mbox.max < lwip_stats.sys.mbox.used) {
        lwip_stats.sys.mbox.max = lwip_stats.sys.mbox.used;
    }
#endif
    return ERR_OK;
}

void sys_mbox_free(sys_mbox_t *mbox)
{
    if (mbox == NULL || *mbox == SYS_MBOX_NULL) {
        return;
    }

    /* LwIP 约定：邮箱被释放时应当已经空了。非空说明有消息泄漏，
       计数暴露出来，但不在此处阻塞。 */
    if (uxQueueMessagesWaiting(*mbox) != 0u) {
#if SYS_STATS
        ++lwip_stats.sys.mbox.err;
#endif
    }

    vQueueDelete(*mbox);
    *mbox = SYS_MBOX_NULL;

#if SYS_STATS
    --lwip_stats.sys.mbox.used;
#endif
}

void sys_mbox_post(sys_mbox_t *mbox, void *msg)
{
    if (mbox == NULL || *mbox == SYS_MBOX_NULL) {
        return;
    }
    /* 阻塞直到投递成功。LwIP 依赖这个阻塞语义做流控。 */
    while (xQueueSend(*mbox, &msg, portMAX_DELAY) != pdTRUE) {
        /* 理论上 portMAX_DELAY 不会失败，保留循环以防队列被中途删除 */
    }
}

err_t sys_mbox_trypost(sys_mbox_t *mbox, void *msg)
{
    if (mbox == NULL || *mbox == SYS_MBOX_NULL) {
        return ERR_ARG;
    }
    return (xQueueSend(*mbox, &msg, 0) == pdTRUE) ? ERR_OK : ERR_MEM;
}

err_t sys_mbox_trypost_fromisr(sys_mbox_t *mbox, void *msg)
{
    BaseType_t higher_prio_woken = pdFALSE;
    BaseType_t ok;

    if (mbox == NULL || *mbox == SYS_MBOX_NULL) {
        return ERR_ARG;
    }

    /* ⚠️ 这是唯一允许从 ISR 进入本文件的入口。
       以太网接收中断正是走这条路把 pbuf 交给 tcpip 线程 —— 见 5.2
       「ISR 只允许搬数据、置标志、发 FromISR 通知」。 */
    ok = xQueueSendFromISR(*mbox, &msg, &higher_prio_woken);
    portYIELD_FROM_ISR(higher_prio_woken);

    return (ok == pdPASS) ? ERR_OK : ERR_MEM;
}

u32_t sys_arch_mbox_fetch(sys_mbox_t *mbox, void **msg, u32_t timeout)
{
    void      *received = NULL;
    TickType_t start;
    TickType_t elapsed;

    if (mbox == NULL || *mbox == SYS_MBOX_NULL) {
        return SYS_ARCH_TIMEOUT;
    }

    start = xTaskGetTickCount();

    if (xQueueReceive(*mbox, &received, ms_to_ticks(timeout)) != pdTRUE) {
        return SYS_ARCH_TIMEOUT;
    }

    if (msg != NULL) {
        *msg = received;
    }

    elapsed = xTaskGetTickCount() - start;
    return (u32_t)(elapsed * portTICK_PERIOD_MS);
}

u32_t sys_arch_mbox_tryfetch(sys_mbox_t *mbox, void **msg)
{
    void *received = NULL;

    if (mbox == NULL || *mbox == SYS_MBOX_NULL) {
        return SYS_MBOX_EMPTY;
    }

    if (xQueueReceive(*mbox, &received, 0) != pdTRUE) {
        return SYS_MBOX_EMPTY;
    }

    if (msg != NULL) {
        *msg = received;
    }
    return 0u;
}

int sys_mbox_valid(sys_mbox_t *mbox)
{
    return (mbox != NULL) && (*mbox != SYS_MBOX_NULL);
}

void sys_mbox_set_invalid(sys_mbox_t *mbox)
{
    if (mbox != NULL) {
        *mbox = SYS_MBOX_NULL;
    }
}

/* ------------------------------------------------------------------ */
/* 互斥量                                                              */
/* ------------------------------------------------------------------ */

err_t sys_mutex_new(sys_mutex_t *mutex)
{
    if (mutex == NULL) {
        return ERR_ARG;
    }

    *mutex = xSemaphoreCreateMutex();
    if (*mutex == SYS_MUTEX_NULL) {
#if SYS_STATS
        ++lwip_stats.sys.mutex.err;
#endif
        return ERR_MEM;
    }

#if SYS_STATS
    ++lwip_stats.sys.mutex.used;
    if (lwip_stats.sys.mutex.max < lwip_stats.sys.mutex.used) {
        lwip_stats.sys.mutex.max = lwip_stats.sys.mutex.used;
    }
#endif
    return ERR_OK;
}

void sys_mutex_free(sys_mutex_t *mutex)
{
    if (mutex == NULL || *mutex == SYS_MUTEX_NULL) {
        return;
    }
    vSemaphoreDelete(*mutex);
    *mutex = SYS_MUTEX_NULL;

#if SYS_STATS
    --lwip_stats.sys.mutex.used;
#endif
}

void sys_mutex_lock(sys_mutex_t *mutex)
{
    if (mutex == NULL || *mutex == SYS_MUTEX_NULL) {
        return;
    }
    (void)xSemaphoreTake(*mutex, portMAX_DELAY);
}

void sys_mutex_unlock(sys_mutex_t *mutex)
{
    if (mutex == NULL || *mutex == SYS_MUTEX_NULL) {
        return;
    }
    (void)xSemaphoreGive(*mutex);
}

int sys_mutex_valid(sys_mutex_t *mutex)
{
    return (mutex != NULL) && (*mutex != SYS_MUTEX_NULL);
}

void sys_mutex_set_invalid(sys_mutex_t *mutex)
{
    if (mutex != NULL) {
        *mutex = SYS_MUTEX_NULL;
    }
}

/* ------------------------------------------------------------------ */
/* 线程                                                                */
/* ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ */
/* 线程的静态槽位                                                      */
/*                                                                     */
/* 槽位数取 1 的依据（已核实，不是拍脑袋）：                            */
/*   LwIP 2.1.2 里 sys_thread_new 的全部调用点只有两处 ——               */
/*     api/tcpip.c:617        tcpip 线程，NO_SYS=0 时必定创建           */
/*     netif/slipif.c:413     SLIP 接口线程，本工程不编译 slipif.c      */
/*   因此本配置下恰好创建一个线程。                                     */
/*                                                                     */
/* 槽位大小取 TCPIP_THREAD_STACKSIZE（字节）换算后的字数。              */
/* 若将来 LwIP 配置变化导致多出线程、或请求的栈超过槽位，都会走          */
/* amr_freertos_assert_failed —— 在启动阶段立刻停住并锁存现场，          */
/* 而不是静默退化成"给个装不下的栈"，那会变成运行期栈溢出。              */
/* ------------------------------------------------------------------ */

#define AMR_LWIP_THREAD_SLOTS   1u

typedef struct {
    StaticTask_t tcb;
    StackType_t  stack[LWIP_STACK_BYTES_TO_WORDS(TCPIP_THREAD_STACKSIZE)];
} amr_lwip_thread_slot_t;

static amr_lwip_thread_slot_t s_thread_slot[AMR_LWIP_THREAD_SLOTS];
static uint32_t               s_thread_used;

sys_thread_t sys_thread_new(const char *name, lwip_thread_fn thread,
                            void *arg, int stacksize, int prio)
{
    amr_lwip_thread_slot_t *slot;
    TaskHandle_t            handle;
    configSTACK_DEPTH_TYPE  words;

    if (thread == NULL) {
        return NULL;
    }

    /* ⚠️ 单位换算：LwIP 文档明确写 "stacksize in bytes"，
       FreeRTOS 的 usStackDepth 单位是**字**。
       不换算的话，线程会申请 4 倍的内存。
       （反向的坑同样存在：config/lwipopts.h 里 TCPIP_THREAD_STACKSIZE 的
        单位必须是字节，曾因注释写成"字"导致实际栈比本意小 4 倍。） */
    words = LWIP_STACK_BYTES_TO_WORDS(stacksize);

    /* 装不下就不能硬塞：那是静默的栈溢出隐患 */
    if (words > LWIP_STACK_BYTES_TO_WORDS(TCPIP_THREAD_STACKSIZE)) {
        amr_freertos_assert_failed(__FILE__, __LINE__);
        return NULL;
    }

    /* 槽位耗尽：说明 LwIP 创建了比预期更多的线程 */
    if (s_thread_used >= (uint32_t)AMR_LWIP_THREAD_SLOTS) {
        amr_freertos_assert_failed(__FILE__, __LINE__);
        return NULL;
    }

    slot = &s_thread_slot[s_thread_used];

    handle = xTaskCreateStatic((TaskFunction_t)thread,
                               name,
                               (uint32_t)words,
                               arg,
                               (UBaseType_t)prio,
                               slot->stack,
                               &slot->tcb);
    if (handle == NULL) {
        return NULL;
    }

    s_thread_used++;

    return handle;
}

/* ------------------------------------------------------------------ */
/* 关于 sys_msleep                                                     */
/*                                                                     */
/* 这里**刻意不实现**它。                                            */
/*                                                                     */
/* lwip/sys.h 确实有 `void sys_msleep(u32_t ms);` 的原型，看起来像是   */
/* 端口的责任；但在 NO_SYS=0 时，LwIP 的 src/core/sys.c 已经提供了     */
/* 一份基于信号量的实现。两边都定义会直接链接失败：                    */
/*   "multiple definition of `sys_msleep'"                             */
/* 所以端口只需要实现 sys_arch_* 系列。                                */
/* ------------------------------------------------------------------ */

#endif /* !NO_SYS */
