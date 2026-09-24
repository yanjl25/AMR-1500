/**
 * @file    arch/cc.h
 * @brief   LwIP 的编译器/平台抽象 —— 裸机 GCC (Cortex-M4F) 版。
 *
 * `lwip/arch.h` 第 48 行会 `#include "arch/cc.h"`，端口必须在这里提供：
 *   - 定宽整数类型别名（u8_t / s16_t / ...）
 *   - 结构体打包宏（协议头依赖它，写错会导致收发报文全部解析错位）
 *   - 格式化字符串与断言/诊断出口
 *
 * 注意 arch.h 的原文要求：「All defines related to this section must not be
 * placed in lwipopts.h, but in arch/cc.h!」—— 这些是**移植属性**而非 LwIP 选项，
 * 放错地方会在换平台时被静默继承。
 */

#ifndef LWIP_ARCH_CC_H
#define LWIP_ARCH_CC_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* LwIP 2.1.2 的 socket 层直接用系统 errno（它自己不再提供一份），
 * 端口必须在 cc.h 里把它引进来。少了这个会报一串：
 *   'ENOMEM' / 'EBADF' / 'ENXIO' undeclared
 *   'errno' undeclared
 * 对应源码：src/api/err.c、src/api/sockets.c、src/api/if_api.c */
#include <errno.h>

/* 配合 lwipopts.h 里的 LWIP_TIMEVAL_PRIVATE = 0：
 * 让 LwIP 使用 newlib 提供的 struct timeval，而不是自己再定义一份
 * （两份会冲突，报 "redefinition of 'struct timeval'"）。
 * 这正是 LwIP sockets.h 第 515 行注释要求的做法。 */
#include <sys/time.h>

/* ------------------------------------------------------------------ */
/* 标准头可用性 —— 全部置 0，表示"用编译器自带的"，不需要 LwIP 自备实现 */
/* ------------------------------------------------------------------ */

#define LWIP_NO_STDINT_H    0
#define LWIP_NO_INTTYPES_H  0
#define LWIP_NO_LIMITS_H    0
#define LWIP_NO_CTYPE_H     0
#define LWIP_NO_STDDEF_H    0
#define LWIP_NO_STRING_H    0

/* ------------------------------------------------------------------ */
/* 字节序：Cortex-M 是小端                                             */
/*                                                                     */
/* 这里**刻意不定义 BYTE_ORDER**：                                    */
/*   newlib 的 <machine/endian.h>（经 <stdio.h> -> <sys/types.h> 引入）*/
/*   已经把 BYTE_ORDER 定义为 1234；我们再定义一次会报                */
/*   "warning: BYTE_ORDER redefined"，而且在 -Werror 下直接变成错误。  */
/*                                                                     */
/*   数值上两边是一致的：newlib 的 BYTE_ORDER=1234 就是 LwIP 的         */
/*   LITTLE_ENDIAN=1234，所以 LwIP 内部 `BYTE_ORDER == LITTLE_ENDIAN`  */
/*   的判断仍然成立。LwIP 的 arch.h 本身也有 #ifndef BYTE_ORDER 兜底。 */
/* ------------------------------------------------------------------ */

/* ------------------------------------------------------------------ */
/* 定宽类型别名                                                        */
/* ------------------------------------------------------------------ */

typedef uint8_t   u8_t;
typedef int8_t    s8_t;
typedef uint16_t  u16_t;
typedef int16_t   s16_t;
typedef uint32_t  u32_t;
typedef int32_t   s32_t;
typedef uintptr_t mem_ptr_t;

/* ------------------------------------------------------------------ */
/* printf 格式化串                                                     */
/*                                                                     */
/* arm-none-eabi 下 uint32_t 是 unsigned long，故用 "lu"/"ld"/"lx"。   */
/* 这些宏只在 LwIP 的调试输出里用到（LWIP_DEBUG 默认关闭），           */
/* 但如果格式串写错，开了调试就会打印出垃圾值。                        */
/* ------------------------------------------------------------------ */

#define U16_F   "hu"
#define S16_F   "hd"
#define X16_F   "hx"
#define U32_F   "lu"
#define S32_F   "ld"
#define X32_F   "lx"
#define SZT_F   "lu"

/* ------------------------------------------------------------------ */
/* 结构体打包                                                          */
/*                                                                     */
/* ⚠️ 这一组是 LwIP 端口最容易出错的地方。                              */
/*    IP / TCP / UDP / ARP 的报文头都靠它保证字段紧排；                */
/*    若打包失效，结构体里会插入对齐填充，收到的报文将整体错位，       */
/*    表现为"能 ping 通但 TCP 建不起来"这类诡异现象。                  */
/*    GCC 用 __attribute__((packed))，不依赖 #pragma pack。            */
/* ------------------------------------------------------------------ */

#define PACK_STRUCT_BEGIN
#define PACK_STRUCT_STRUCT      __attribute__((__packed__))
#define PACK_STRUCT_END
#define PACK_STRUCT_FIELD(x)    x

/* ------------------------------------------------------------------ */
/* 断言                                                                */
/*                                                                     */
/* 刻意**不用** LwIP 默认的 abort()：                                  */
/*   newlib-nano 的 abort() 会走 semihosting 或死循环，行为不确定，     */
/*   而且拿不到文件名/行号。这里转交平台层的统一故障入口。             */
/*   实现见 platform/freertos_hooks.c 的 amr_lwip_assert()。           */
/* ------------------------------------------------------------------ */

void amr_lwip_assert(const char *msg, const char *file, int line);

#define LWIP_PLATFORM_ASSERT(x) \
    do { if ((x) == 0) { amr_lwip_assert(#x, __FILE__, __LINE__); } } while (0)

/* 诊断输出：LwIP 只在 LWIP_DEBUG 打开时使用，这里保留 printf 实现 */
#ifndef LWIP_PLATFORM_DIAG
#define LWIP_PLATFORM_DIAG(x)   do { printf x; } while (0)
#endif

/* ------------------------------------------------------------------ */
/* 随机数                                                              */
/*                                                                     */
/* 用于 TCP 初始序列号 / DHCP 事务 ID。当前固定 IP、以 UDP 为主，       */
/* 对随机质量不敏感，直接用 libc 的 rand()。                           */
/* ------------------------------------------------------------------ */

#define LWIP_RAND()     ((u32_t)rand())

#endif /* LWIP_ARCH_CC_H */
