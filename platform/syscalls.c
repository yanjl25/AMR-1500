/**
 * @file    syscalls.c
 * @brief   newlib 系统调用桩 —— 让 printf 这类标准库函数能在裸机上落地。
 *
 * 为什么需要它：
 *   newlib 的 stdio 内部会调用一组 POSIX 系统调用（_fstat / _isatty /
 *   _lseek / _close / _read …）。用 -specs=nosys.specs 链接时，这些由
 *   libnosys 提供，但链接器会对每个桩报一句
 *       "warning: _close is not implemented and will always fail"
 *   噪声很大，而且 _fstat/_isatty 返回错误会让 stdio 的缓冲策略退化。
 *
 * 这里给出**符合嵌入式语义**的实现：
 *   - 只有一个"终端"（调试串口），故 _isatty 恒为真、_lseek 恒成功
 *   - 不做文件系统，_open/_close 直接失败
 *   - 真正的输出由 app/main.c 的 _write() 落到**网口**（UDP 单播，
 *     实现在 app/net.c；网络没起来时自动回退 UART4）
 *
 * 注意 _exit：newlib 在 abort()/exit() 时会调用它。这里**不停在死循环里
 * 假装复位**，而是交给平台的统一故障入口 —— 与 FreeRTOS 回调、CPU 异常
 * 处理保持同一个语义：先锁存、再等看门狗。
 */

#include <sys/stat.h>
#include <sys/types.h>
#include <errno.h>
#include <stddef.h>

#undef errno
extern int errno;

/* 由 platform/freertos_hooks.c 提供。
 * noreturn 属性是必需的：_exit() 本身被 newlib 声明为 noreturn，
 * 若这里不告诉编译器"调用后不可达"，GCC 13 会报
 *     error: 'noreturn' function does return [-Werror]
 * 而且这条错误会让整个构建失败，不是可忽略的噪声。 */
void amr_exit_trap(int status) __attribute__((noreturn));

int _close(int file)
{
    (void)file;
    return -1;
}

int _fstat(int file, struct stat *st)
{
    (void)file;
    if (st == NULL) {
        errno = EINVAL;
        return -1;
    }
    /* 字符设备：stdio 据此不做块缓冲，printf 立刻可见 */
    st->st_mode = S_IFCHR;
    return 0;
}

int _isatty(int file)
{
    (void)file;
    return 1;
}

int _lseek(int file, int ptr, int dir)
{
    (void)file;
    (void)ptr;
    (void)dir;
    return 0;
}

int _read(int file, char *ptr, int len)
{
    (void)file;
    (void)ptr;
    (void)len;
    return 0;
}

int _getpid(void)
{
    return 1;
}

int _kill(int pid, int sig)
{
    (void)pid;
    (void)sig;
    errno = EINVAL;
    return -1;
}

void _exit(int status)
{
    amr_exit_trap(status);
}
