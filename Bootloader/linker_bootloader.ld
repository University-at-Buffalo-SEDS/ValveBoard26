ENTRY(Reset_Handler)

PHDRS
{
  text PT_LOAD FLAGS(5); /* read + execute */
  data PT_LOAD FLAGS(6); /* read + write */
}

/* The first 128 bytes of SRAM hold the LaunchCore boot-info block the
 * bootloader writes just before the jump (docs/boot_info.md). The bootloader's
 * own data, bss and stack stay out of it; the application script reserves the
 * same block. */
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x08000000, LENGTH = 32K
  LAUNCHCORE_BOOT_INFO (rw) : ORIGIN = 0x20000000, LENGTH = 128
  RAM   (rwx) : ORIGIN = 0x20000080, LENGTH = 112K - 128
}

_estack = ORIGIN(RAM) + LENGTH(RAM);
_Min_Heap_Size = 0;
/* Ed25519 verification (Monocypher, ~2 KiB) runs on top of the 256-byte
 * validation chunk and the core's call chain. */
_Min_Stack_Size = 0x2000;

SECTIONS
{
  /* No-init: the startup code neither loads nor zeroes it. */
  .launchcore_boot_info (NOLOAD) :
  {
    __launchcore_boot_info_start = .;
    . = . + 128;
    __launchcore_boot_info_end = .;
  } > LAUNCHCORE_BOOT_INFO :NONE
  .isr_vector : { . = ALIGN(4); KEEP(*(.isr_vector)); . = ALIGN(4); } > FLASH :text
  .text :
  {
    . = ALIGN(4);
    *(.text .text*)
    *(.rodata .rodata*)
    *(.glue_7 .glue_7t)
    KEEP(*(.init))
    KEEP(*(.fini))
    . = ALIGN(4);
    _etext = .;
  } > FLASH :text
  .ARM.extab : { *(.ARM.extab* .gnu.linkonce.armextab.*) } > FLASH :text
  .ARM :
  {
    __exidx_start = .;
    *(.ARM.exidx*)
    __exidx_end = .;
  } > FLASH :text
  .preinit_array :
  {
    PROVIDE_HIDDEN(__preinit_array_start = .);
    KEEP(*(.preinit_array*))
    PROVIDE_HIDDEN(__preinit_array_end = .);
  } > FLASH :text
  .init_array :
  {
    PROVIDE_HIDDEN(__init_array_start = .);
    KEEP(*(SORT(.init_array.*))) KEEP(*(.init_array*))
    PROVIDE_HIDDEN(__init_array_end = .);
  } > FLASH :text
  .fini_array :
  {
    PROVIDE_HIDDEN(__fini_array_start = .);
    KEEP(*(SORT(.fini_array.*))) KEEP(*(.fini_array*))
    PROVIDE_HIDDEN(__fini_array_end = .);
  } > FLASH :text

  _sidata = LOADADDR(.data);
  .data :
  {
    . = ALIGN(4);
    _sdata = .;
    *(.data .data*)
    . = ALIGN(4);
    _edata = .;
  } > RAM AT > FLASH :data

  .bss (NOLOAD) :
  {
    . = ALIGN(4);
    _sbss = .;
    __bss_start__ = _sbss;
    *(.bss .bss*) *(COMMON)
    . = ALIGN(4);
    _ebss = .;
    __bss_end__ = _ebss;
  } > RAM :NONE

  ._user_heap_stack (NOLOAD) :
  {
    . = ALIGN(8);
    PROVIDE(end = .);
    PROVIDE(_end = .);
    . = . + _Min_Heap_Size + _Min_Stack_Size;
    . = ALIGN(8);
  } > RAM :NONE

  /DISCARD/ : { *(.note.GNU-stack) }
}
