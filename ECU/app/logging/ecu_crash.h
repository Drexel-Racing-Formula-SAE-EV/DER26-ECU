/*
 * ecu_crash.h - what stopped the ECU, kept through a reset and a power-off.
 * Author: Mahad Faisal* (2026)
 *
 * After a hard fault, a failed assert or a stack overflow: outputs safe, save the
 * record in RAM that survives a reset, reset at once. The next start writes it to
 * flash (logic/faults/crash_log.h), to the SD log and once to CAN. A watchdog reset
 * makes a record too, with the task that stopped.
 */
#ifndef ECU_CRASH_H
#define ECU_CRASH_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "logic/faults/crash_log.h"

#define ECU_CRASH_CAN_ID 0x6F1u /* crash_frame_encode() */

/* Tools/logs/read_crash.py has the same numbers. */
typedef enum
{
    ECU_CRASH_HARD_FAULT = 1,
    ECU_CRASH_MEM_MANAGE,
    ECU_CRASH_BUS_FAULT,
    ECU_CRASH_USAGE_FAULT,
    ECU_CRASH_ASSERT,           /* detail: line */
    ECU_CRASH_STACK_OVERFLOW,
    ECU_CRASH_MALLOC,
    ECU_CRASH_NMI,
    ECU_CRASH_CLOCK,            /* the crystal stopped */
} ecu_crash_reason_t;

typedef enum
{
    ECU_WATCHDOG_ERROR_TASK = 0,    /* the task that feeds it stopped itself */
    ECU_WATCHDOG_TASK_STUCK,        /* stuck_tasks */
    ECU_WATCHDOG_STARTUP,           /* a task or the board did not start */
} ecu_crash_watchdog_t;

/* stuck_tasks */
#define ECU_TASK_APPS 0x01u
#define ECU_TASK_BSE  0x02u
#define ECU_TASK_BPPC 0x04u
#define ECU_TASK_RTD  0x08u
#define ECU_TASK_CAN  0x10u
#define ECU_TASK_COOL 0x20u

/* Once, before the scheduler runs and with the outputs off. */
void ecu_crash_start(uint32_t reset_cause, const crash_flash_t *flash);
/* Every cycle of the error task. */
void ecu_crash_alive(uint32_t stuck_tasks, bool startup_fault, uint32_t now_ms);

/* None of these return. The CPU fault handlers pass their own return code and the
 * stack pointer they were entered with. */
void ecu_crash_exception(ecu_crash_reason_t reason, uintptr_t exc_return, uintptr_t msp);
void ecu_crash_assert(uint32_t line);
void ecu_crash_stop(ecu_crash_reason_t reason, const char *task);

/* The last crash. is_new: it ended the run before this one. False: none known. */
bool ecu_crash_last(crash_record_t *out, bool *is_new);
/* Number of this run, 1 after a power-off. */
uint32_t ecu_crash_run(void);
/* One line without commas. */
void ecu_crash_text(const crash_record_t *record, char *out, size_t size);
/* The calls that led to the last crash (drivers/call_stack.h). False: none known. */
bool ecu_crash_last_calls(crash_calls_t *out);
void ecu_crash_calls_text(const crash_calls_t *calls, char *out, size_t size);
#endif
