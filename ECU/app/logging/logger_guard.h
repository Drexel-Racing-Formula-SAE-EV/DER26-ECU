/*
 * logger_guard.h - a crash of the SD logger stops only the logger.
 * Author: Mahad Faisal* (2026)
 *
 * Bench only, off by default: ECU_LOGGER_CONTAINED=1. The logger then runs without
 * privileges. It can write its own 16 KB, the SD card's SPI and port G (chip select); it
 * can read the rest of the RAM but the kernel's, and no other register. Everything else is
 * a memory fault, and a fault of the logger itself no longer resets the ECU: the handler
 * parks the task, the error task deletes it and after 100 ms has it started again (by the
 * "Log feed" task) with empty memory and a new session, up to 3 times, then leaves it off.
 * A fault of any other task, in an interrupt or inside a kernel call does what it does today.
 * docs/ecu/LOGGER_CONTAINMENT.md
 */
#ifndef LOGGER_GUARD_H
#define LOGGER_GUARD_H
#include <stdbool.h>
#include <stdint.h>

#include "FreeRTOS.h"
#include "task.h"
#include "config/ecu_config.h"

#ifndef LOGGER_GUARD_RESTARTS
#define LOGGER_GUARD_RESTARTS    3u
#endif
#define LOGGER_GUARD_RESTART_MS  100u

typedef struct
{
    uint32_t faults;        /* since the start of the ECU */
    uint32_t pc;            /* of the last one, 0: not known, the stack was gone */
    uint32_t address;       /* that it tried to use, 0: not known */
    uint32_t cfsr;
    uint32_t ms;
    char task[12];
} logger_guard_fault_t;

#if ECU_LOGGER_CONTAINED
/* Memory of the logger; the build script puts the FatFs and SD card files there too. */
#define LOGGER_OWN __attribute__((section(".logger_own")))
#define LOGGER_GUARD_STACK_WORDS 2304u  /* over 8 KB, so that its region is 16 KB */

/* First thing in main(). */
void logger_guard_load(void);
/* The logger's task, without privileges. empty(): after a crash, before the next start. */
TaskHandle_t logger_guard_start(TaskFunction_t logger, void (*empty)(void), void *app);
/* Error task, every cycle. */
void logger_guard_poll(uint32_t now_ms);
/* It crashed once too often and stays off. */
bool logger_guard_off(void);
/* The last fault, false: none. */
bool logger_guard_fault(logger_guard_fault_t *out);
/* For the files on the card. The logger may not read the clock: log_feed.c keeps the time
 * for it, at most a second old. */
uint32_t log_feed_fattime(void);
uint32_t read_fattime(void);    /* fatfs.c, from the clock */
#else
#define LOGGER_OWN
static inline void logger_guard_load(void) {}
static inline void logger_guard_poll(uint32_t now_ms) { (void)now_ms; }
static inline bool logger_guard_off(void) { return false; }
static inline bool logger_guard_fault(logger_guard_fault_t *out) { (void)out; return false; }
#endif
#endif
