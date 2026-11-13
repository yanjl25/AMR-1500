/*
 * STM32F407ZET6 链接脚本
 * ---------------------------------------------------------------------------
 *   Flash : 512 KB @ 0x08000000
 *   SRAM1 : 112 KB @ 0x20000000   ┐
 *   SRAM2 :  16 KB @ 0x2001C000   ┘ 连续 128 KB，**DMA 可达**
 *   CCM   :  64 KB @ 0x10000000      **DMA 不可达**（只连 CPU 的 D/S 总线）
 *
 * ⚠️ 本文件最重要的一条约束：CCM 区不能被 DMA 访问。
 *
 *   以太网 DMA 描述符与收发缓冲、LwIP 内存池、以及任何走 DMA 的外设缓冲
 *   （UART TX/RX、SPI）**必须落在 RAM 区**，绝不能落进 CCM。
 *   放错的典型症状是「以太网完全不通」或「偶发丢包/串口数据错乱」，
 *   而且不会报错、极难定位 —— 所以这里用独立的 .ccmram 段做物理隔离，
 *   而不是靠人记着"别放那儿"。
 *
 *   .ccmram 段只能用显式标注进入：
 *       static uint8_t diag_buf[4096] __attribute__((section(".ccmram")));
 *   适合放：诊断统计、控制环中间量等 CPU 独占数据。
 *
 *   依据：DEVELOPMENT_GUIDE.md 5.8「RAM 预算」。
 */

ENTRY(Reset_Handler)

/* 栈顶：RAM 区最高地址 */
_estack = ORIGIN(RAM) + LENGTH(RAM);
__amr_handoff_start__ = DEFINED(__amr_ota_app) ? 0x2001FF80 : 0;

/* 堆栈保留量（仅用于 ._user_heap_stack 做溢出保护，不实际占满） */
_Min_Heap_Size  = 0x200;   /*  512 B */
_Min_Stack_Size = 0x400;   /* 1024 B */

MEMORY
{
  /* Explicit OTA profile reserves sectors 0..3; ordinary builds stay unchanged. */
  FLASH (rx)  : ORIGIN = DEFINED(__amr_ota_app) ? 0x08010000 : 0x08000000,
               LENGTH = DEFINED(__amr_ota_app) ? 448K : 512K
  RAM   (rwx) : ORIGIN = 0x20000000, LENGTH = DEFINED(__amr_ota_app) ? (128K - 128) : 128K
  CCM   (rwx) : ORIGIN = 0x10000000, LENGTH = 64K
}

SECTIONS
{
  /* ---- 中断向量表 ---- */
  .isr_vector :
  {
    . = ALIGN(4);
    KEEP(*(.isr_vector))
    . = ALIGN(4);
  } >FLASH

  /* ---- 代码 ---- */
  .text :
  {
    . = ALIGN(4);
    *(.text)
    *(.text*)
    *(.glue_7)
    *(.glue_7t)
    *(.eh_frame)

    KEEP(*(.init))
    KEEP(*(.fini))

    . = ALIGN(4);
    _etext = .;
  } >FLASH

  /* ---- 只读数据 ---- */
  .rodata :
  {
    . = ALIGN(4);
    *(.rodata)
    *(.rodata*)
    . = ALIGN(4);
  } >FLASH

  /* ---- 异常处理索引 ---- */
  .ARM.extab :
  {
    *(.ARM.extab* .gnu.linkonce.armextab.*)
  } >FLASH

  .ARM :
  {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } >FLASH

  /* ---- C++ 构造/析构数组（当前全 C，保留以便将来扩展） ----
   *
   * 属性 (READONLY) 是必须的：这三个 section 的输入段本身带 **W（可写）标志**
   * （构造函数数组在设计上要允许运行期写入）。若照原样放进 FLASH，
   * 链接器会把整个 FLASH 段标成 RWE，并警告：
   *     "amr_firmware has a LOAD segment with RWX permissions"
   * 我们从不写它们，因此显式声明为只读，让 FLASH 段恢复成 R E。
   * （rd 支持 (READONLY) 需要 binutils >= 2.37，本项目工具链满足。）
   */
  .preinit_array (READONLY) :
  {
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } >FLASH

  .init_array (READONLY) :
  {
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*)))
    KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
  } >FLASH

  .fini_array (READONLY) :
  {
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*)))
    KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } >FLASH

  /* ---- 已初始化数据：运行时在 RAM，加载镜像在 FLASH ---- */
  _sidata = LOADADDR(.data);

  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data)
    *(.data*)
    . = ALIGN(4);
    _edata = .;
  } >RAM AT> FLASH

  /* ---- 未初始化数据 ---- */
  . = ALIGN(4);
  .bss :
  {
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss)
    *(.bss*)
    *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } >RAM

  /* ---- 堆栈溢出保护边界 ---- */
  ._user_heap_stack :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size;
    . = . + _Min_Stack_Size;
    . = ALIGN(8);
  } >RAM

  /*
   * ---- CCM 区（NOLOAD）----
   *
   * 刻意使用 NOLOAD：CCM 段**不做上电初始化**。
   * 原因：ST 的 GCC 启动文件（startup_stm32f407xx.s）只搬运 .data、清零 .bss，
   *       不认识 .ccmram；若给它一个 FLASH 加载地址却不搬运，内容会是随机值。
   * 所以约定：放进 CCM 的变量由使用者自行初始化。
   *       （CCM 的定位是"大块 CPU 独占缓冲"，本来也不需要初值。）
   */
  . = ALIGN(4);
  .ccmram (NOLOAD) :
  {
    . = ALIGN(4);
    _sccmram = .;
    *(.ccmram)
    *(.ccmram*)
    . = ALIGN(4);
    _eccmram = .;
  } >CCM

  /* Versioned CPU-only reset evidence. Deliberately outside _sccmram.._eccmram
     and all startup BSS loops; Boot never clears CCM. No power-loss guarantee. */
  .trace_retained 0x1000FC00 (NOLOAD) :
  {
    . = ALIGN(8);
    KEEP(*(.trace_retained))
    . = ALIGN(8);
  } >CCM

  /*
   * ---- 关于「丢弃未用库代码」 ----
   *
   * ST 的官方链接脚本在这里有一坨：
   *     /DISCARD/ : { libc.a(*) libm.a(*) libgcc.a(*) }
   * 本脚本**刻意不保留它**，理由有两条：
   *
   *   1. 冗余。链接时已经开了 -Wl,--gc-sections 且各段按
   *      -ffunction-sections -fdata-sections 切分，未被引用的函数/数据
   *      本来就会被回收，不需要再用 DISCARD 粗暴地扫一遍。
   *
   *   2. 危险。`libc.a(*)` 是"把所有未被其它规则收走的 libc 段全部扔掉"。
   *      它不区分"没被引用"和"被间接需要但匹配规则没覆盖到"，
   *      属于会静默丢东西的做法。真出问题时表现为某个标准库函数
   *      变成野指针或链接期莫名缺符号，极难定位。
   *
   * 如果将来发现镜像偏大，正确的做法是先看 --print-memory-usage 与 .map，
   * 而不是把这几行加回来。
   */

  .ARM.attributes 0 : { *(.ARM.attributes) }
}

/* ---- 编译期容量检查：越界直接链接失败，不留给运行时 ---- */
ASSERT(_eccmram <= ORIGIN(CCM) + LENGTH(CCM), "CCM 区溢出")
ASSERT(SIZEOF(.trace_retained) <= 1024, "Trace retained journal exceeds budget")
ASSERT(_eccmram <= 0x1000FC00, "CCM data overlaps fixed reset evidence")
ASSERT(_ebss    <= ORIGIN(RAM) + LENGTH(RAM), "RAM 区溢出")
ASSERT(_etext   <= ORIGIN(FLASH) + LENGTH(FLASH), "FLASH 区溢出")
