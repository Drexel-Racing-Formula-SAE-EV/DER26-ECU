/* mps2_an500.ld with the simulated SD card in the 16 MB at 0x60000000.
 * Author: Mahad Faisal* (2026) */
ENTRY(Reset_Handler)
MEMORY
{
  FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 4M
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 512K     /* as on the boards */
  CARD (rw)  : ORIGIN = 0x60000000, LENGTH = 16M
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS
{
  .text : { KEEP(*(.isr_vector)) *(.text*) *(.rodata*) . = ALIGN(8); _etext = .; } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  .card (NOLOAD) : { *(.sd_card) *sd_card_sim.c.o(.data* .bss* COMMON) } > CARD
  .data : { _sdata = .; *(.data*) . = ALIGN(8); _edata = .; } > RAM AT > FLASH
  _sidata = LOADADDR(.data);
  .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(8); _ebss = .; } > RAM
  .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(8); end = .; } > RAM
}
