ENTRY(Reset_Handler)
MEMORY {
  FLASH (rx) : ORIGIN = 0x08000000, LENGTH = 64K
  RAM (rwx) : ORIGIN = 0x20000000, LENGTH = 128K - 128
}
PHDRS {
  flash PT_LOAD FLAGS(5);
  ram_code PT_LOAD FLAGS(5);
  ram_data PT_LOAD FLAGS(6);
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
__amr_handoff_start__ = 0x2001FF80;
SECTIONS {
  .isr_vector : { KEEP(*(.isr_vector)) . = ALIGN(4); } >FLASH :flash
  .text : { *(.text*) *(.rodata*) *(.glue_7*) KEEP(*(.init)) KEEP(*(.fini)) . = ALIGN(4); } >FLASH :flash
  .ARM.extab : { *(.ARM.extab*) } >FLASH :flash
  .ARM.exidx : { __exidx_start = .; *(.ARM.exidx*) __exidx_end = .; } >FLASH :flash
  .preinit_array (READONLY) : {
    PROVIDE_HIDDEN(__preinit_array_start = .); KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } >FLASH :flash
  .init_array (READONLY) : {
    PROVIDE_HIDDEN(__init_array_start = .); KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
  } >FLASH :flash
  .fini_array (READONLY) : {
    PROVIDE_HIDDEN(__fini_array_start = .); KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } >FLASH :flash
  /* Startup copies RAM code then data as one contiguous initialized region.
   * Separate PHDR permissions avoid writable executable LOAD segments. */
  .ramfunc : {
    . = ALIGN(4); __ramfunc_start__ = .; *(.ramfunc*) . = ALIGN(4); __ramfunc_end__ = .;
  } >RAM AT>FLASH :ram_code
  _sdata = ADDR(.ramfunc);
  _sidata = LOADADDR(.ramfunc);
  .data : { *(.data*) . = ALIGN(4); _edata = .; } >RAM AT>FLASH :ram_data
  .bss (NOLOAD) : {
    . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .;
    . = ALIGN(8); . += 2048; __stack_reserve_end = .;
  } >RAM :ram_data
  .ARM.attributes 0 : { *(.ARM.attributes) }
}
ASSERT(ADDR(.data) == ADDR(.ramfunc) + SIZEOF(.ramfunc), "RAM startup copy must be contiguous")
ASSERT(LOADADDR(.data) == LOADADDR(.ramfunc) + SIZEOF(.ramfunc), "Flash startup load must be contiguous")
ASSERT(LOADADDR(.data) + SIZEOF(.data) <= ORIGIN(FLASH) + LENGTH(FLASH), "Bootloader Flash overflow")
ASSERT(__stack_reserve_end <= _estack, "Bootloader RAM/stack overflow")
