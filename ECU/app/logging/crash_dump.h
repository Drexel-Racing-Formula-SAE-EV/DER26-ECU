/*
 * crash_dump.h - memory of the ECU at a crash, for a debugger on a PC.
 * Author: Mahad Faisal* (2026)
 *
 * Bench only, off by default: ECU_CRASH_DUMP=1. After a CPU fault CrashCatcher
 * (board/Middlewares/Third_Party/CrashCatcher) puts the registers, the stack that was
 * in use, every task control block, the scheduler's lists and `app` in RAM that
 * survives a reset. The next run writes it to the SD card as CRASH###.DMP.
 * docs/ecu/CRASH_DUMP.md says how to open it.
 */
#ifndef CRASH_DUMP_H
#define CRASH_DUMP_H
#include <stdbool.h>
#include <stdint.h>

#ifndef ECU_CRASH_DUMP
#define ECU_CRASH_DUMP 0
#endif

#if ECU_CRASH_DUMP
#define CRASH_DUMP_MAX (32u * 1024u)

/* The handlers in stm32f7xx_it.c, which come after the ones in crash_dump.c. */
void HardFault_after_registers(void);
void MemManage_after_registers(void);
void BusFault_after_registers(void);
void UsageFault_after_registers(void);

/* A fault while saving: the crash record is safe already, wait for the watchdog. */
bool crash_dump_busy(void);
/* Outputs safe and interrupts off. Nothing after an assert: no CPU fault, no registers. */
void crash_dump_save(void);
/* What the run before this one left. NULL: nothing. Reads all of it. */
const uint8_t *crash_dump_waiting(uint32_t *size);
/* It is on the card. */
void crash_dump_done(void);
#endif
#endif
