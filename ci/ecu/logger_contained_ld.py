#!/usr/bin/env python3
# Author: Mahad Faisal* (2026)
"""Linker script for ECU_LOGGER_CONTAINED=1, made from the normal one.

    logger_contained_ld.py NORMAL.ld OUT.ld

Adds the places the kernel port with memory protection asks for: the kernel's code and
its entries for the logger, the kernel's data, and the 16 KB of the logger. The hardware
only protects powers of two at multiples of their size.
"""
import sys
from pathlib import Path

CODE = """
  /* ECU_LOGGER_CONTAINED: only privileged code runs the kernel. */
  .privileged_functions : ALIGN(32K)
  {
    __privileged_functions_start__ = .;
    *(privileged_functions)
    . = ALIGN(32K);
    __privileged_functions_end__ = .;
  } >FLASH
  .freertos_system_calls : ALIGN(32)
  {
    __syscalls_flash_start__ = .;
    *(freertos_system_calls)
    . = ALIGN(32);
    __syscalls_flash_end__ = .;
    . = ALIGN(256);     /* no gap before the next section: dfu_pack.py compares ELF and image */
  } >FLASH
  __FLASH_segment_start__ = 0x08000000;
  __FLASH_segment_end__ = 0x08200000;
  __SRAM_segment_start__ = ORIGIN(RAM);
  __SRAM_segment_end__ = ORIGIN(RAM) + LENGTH(RAM);

"""
DATA = """
  .logger_stack (NOLOAD) : ALIGN(16K) { *(.logger_stack) } >RAM
  .logger_own :
  {
    _slogger = .;
    *(.logger_own)
    *_ff.c.o(.data .data.* .bss .bss.* COMMON)
    *_ff_gen_drv.c.o(.data .data.* .bss .bss.* COMMON)
    *_diskio.c.o(.data .data.* .bss .bss.* COMMON)
    *_user_diskio.c.o(.data .data.* .bss .bss.* COMMON)
    *_user_diskio_spi.c.o(.data .data.* .bss .bss.* COMMON)
    *_sdcard_service.c.o(.data .data.* .bss .bss.* COMMON)
    *(.bss.hspi6)
    . = ALIGN(4);
    _elogger = .;
  } >RAM AT> FLASH
  _silogger = LOADADDR(.logger_own);
  ASSERT(ADDR(.logger_own) + SIZEOF(.logger_own) - ADDR(.logger_stack) <= 16K, "the logger's memory must fit in 16 KB")
  .privileged_data : ALIGN(16K)
  {
    __privileged_data_start__ = .;
    *(privileged_data)
    . = ALIGN(16K);
    __privileged_data_end__ = .;
  } >RAM AT> FLASH
  _siprivileged = LOADADDR(.privileged_data);

"""
# The logger calls it, and it is in the first 2 KB of the fast code, closed to the logger.
TICK = "    *(.text.HAL_GetTick .text.HAL_GetTick.*)\n"
text = Path(sys.argv[1]).read_text()
if text.count(TICK) != 1:
    raise SystemExit(f"{sys.argv[1]}: HAL_GetTick is not in the list of the fast code")
text = text.replace(TICK, "")
for marker, block in (("  /* The program code and other data into", CODE), ("  /* Used by the startup to initialize data */", DATA)):
    if text.count(marker) != 1:
        raise SystemExit(f"{sys.argv[1]}: no single place for the sections, looked for: {marker.strip()}")
    text = text.replace(marker, block + marker)
Path(sys.argv[2]).write_text(text)
