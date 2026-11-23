/* boot.ld - the bootloader (boot/boot.c): MCU flash pages 0-3 (fwimg.h). No .data. */
ENTRY(Reset_Handler)
MEMORY
{
  FLASH (rx)  : ORIGIN = 0x8000000,  LENGTH = 8K
  RAM   (xrw) : ORIGIN = 0x20000000, LENGTH = 32K
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS
{
  .isr_vector : { KEEP(*(.isr_vector)) } >FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(8); } >FLASH
  .data : { *(.data*) } >RAM AT> FLASH
  ASSERT(SIZEOF(.data) == 0, "boot.c must not have initialised data")
  .bss (NOLOAD) : { . = ALIGN(4); _sbss = .; *(.bss*) *(COMMON) . = ALIGN(4); _ebss = .; } >RAM
  /DISCARD/ : { *(.ARM.exidx*) *(.ARM.attributes) }
}
