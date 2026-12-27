/* mps2_an500.ld with the places of the kernel port with memory protection, as
 * ci/ecu/logger_contained_ld.py makes them for the board, and the simulated SD card in
 * the 16 MB at 0x60000000. Author: Mahad Faisal* (2026) */
ENTRY(Reset_Handler)
MEMORY
{
  FLASH (rx) : ORIGIN = 0x00000000, LENGTH = 4M
  RAM (rwx)  : ORIGIN = 0x20000000, LENGTH = 512K
  CARD (rw)  : ORIGIN = 0x60000000, LENGTH = 16M
}
_estack = ORIGIN(RAM) + LENGTH(RAM);
__FLASH_segment_start__ = 0;
__FLASH_segment_end__ = 4M;
__SRAM_segment_start__ = ORIGIN(RAM);
__SRAM_segment_end__ = ORIGIN(RAM) + LENGTH(RAM);
SECTIONS
{
  .vectors : { KEEP(*(.isr_vector)) } > FLASH
  .privileged_functions : ALIGN(32K)
  {
    __privileged_functions_start__ = .;
    *(privileged_functions)
    . = ALIGN(32K);
    __privileged_functions_end__ = .;
  } > FLASH
  .freertos_system_calls : ALIGN(32)
  {
    __syscalls_flash_start__ = .;
    *(freertos_system_calls)
    . = ALIGN(32);
    __syscalls_flash_end__ = .;
  } > FLASH
  .text : { *(.text*) *(.rodata*) . = ALIGN(8); _etext = .; } > FLASH
  .ARM.exidx : { *(.ARM.exidx*) } > FLASH
  .card (NOLOAD) : { *(.sd_card) *sd_card_sim.c.o(.data* .bss* COMMON) } > CARD
  .logger_stack (NOLOAD) : ALIGN(16K) { *(.logger_stack) } > RAM
  .logger_own :
  {
    _slogger = .;
    *(.logger_own)
    *ff.c.o(.data* .bss* COMMON)
    *ff_gen_drv.c.o(.data* .bss* COMMON)
    *diskio.c.o(.data* .bss* COMMON)
    *user_diskio_spi.c.o(.data* .bss* COMMON)
    *sdcard_service.c.o(.data* .bss* COMMON)
    . = ALIGN(4);
    _elogger = .;
  } > RAM AT > FLASH
  _silogger = LOADADDR(.logger_own);
  .privileged_data : ALIGN(16K)
  {
    __privileged_data_start__ = .;
    *(privileged_data)
    . = ALIGN(16K);
    __privileged_data_end__ = .;
  } > RAM AT > FLASH
  _siprivileged = LOADADDR(.privileged_data);
  .data : { _sdata = .; *(.data*) . = ALIGN(8); _edata = .; } > RAM AT > FLASH
  _sidata = LOADADDR(.data);
  .bss (NOLOAD) : { _sbss = .; *(.bss*) *(COMMON) . = ALIGN(8); _ebss = .; } > RAM
  .noinit (NOLOAD) : { *(.noinit*) . = ALIGN(8); end = .; } > RAM
}
