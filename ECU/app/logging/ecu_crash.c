/* ecu_crash.c - see ecu_crash.h. Author: Mahad Faisal* (2026) */
#include "app/logging/ecu_crash.h"

#include <stdio.h>
#include <string.h>

#include "app/app.h"
#include "shared/diag/call_stack.h"
#include "app/logging/crash_dump.h"
#include "shared/diag/late_timer.h"
#include "shared/diag/timeline.h"
#include "main.h"

#define CRASH_MAGIC 0x45435232u

typedef struct
{
    uint32_t magic;
    uint32_t boot;
    uint32_t alive_ms;          /* last cycle of the error task */
    uint32_t stuck_tasks;
    uint32_t startup_fault;
    uint32_t firmware_crc;
    uint32_t run_check;         /* CRC of the words above */
    uint32_t record_check;      /* CRC of record; 0 and kind 0: no crash */
    crash_record_t record;
    crash_times_t times;
    uint32_t late_pc;           /* where the program was when refreshes stopped */
    uint32_t late_lr;
    uint32_t late_check;
    uint32_t late_waits_for;
    char late_task[12];
    crash_calls_t calls;        /* its sequence is the number of the run */
} crash_ram_t;

static crash_ram_t ram __attribute__((section(".noinit"), aligned(32)));
static crash_record_t last;
static crash_calls_t last_calls;
static bool last_is_new;

static uint32_t crc32(const void *data, size_t length)
{
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = UINT32_MAX;
    while(length-- != 0u)
    {
        crc ^= *p++;
        for(uint32_t bit = 0u; bit < 8u; bit++)
        {
            crc = (crc >> 1u) ^ (0xEDB88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

/* The D-cache is on: a reset would lose what only the cache holds. */
static void keep(void)
{
    __DSB();
    SCB_CleanDCache_by_Addr((uint32_t *)&ram, (int32_t)sizeof(ram));
}

void ecu_crash_start(uint32_t reset_cause, const crash_flash_t *flash)
{
    const bool cold = (reset_cause & (RCC_CSR_PORRSTF | RCC_CSR_BORRSTF)) != 0u;
    const bool run_ok = (ram.magic == CRASH_MAGIC) &&
        (ram.run_check == crc32(&ram, offsetof(crash_ram_t, run_check)));
    const bool record_ok = run_ok && (ram.record.kind == (uint8_t)CRASH_PANIC) &&
        (ram.record_check == crc32(&ram.record, sizeof(ram.record)));

    /* Each fault gets its own handler and its own reason, as on the AMS. */
    SCB->SHCSR |= SCB_SHCSR_MEMFAULTENA_Msk | SCB_SHCSR_BUSFAULTENA_Msk | SCB_SHCSR_USGFAULTENA_Msk;

    memset(&last, 0, sizeof(last));
    memset(&last_calls, 0, sizeof(last_calls));
    last_is_new = false;
    if(record_ok)
    {
        last = ram.record;
        last_is_new = true;
    }
    else if(run_ok && !cold && ((reset_cause & RCC_CSR_IWDGRSTF) != 0u))
    {
        last.kind = CRASH_WATCHDOG;
        last.reason = (uint8_t)((ram.startup_fault != 0u) ? ECU_WATCHDOG_STARTUP :
            (ram.stuck_tasks != 0u) ? ECU_WATCHDOG_TASK_STUCK : ECU_WATCHDOG_ERROR_TASK);
        last.stuck_tasks = ram.stuck_tasks;
        last.uptime_ms = ram.alive_ms;
        last.boot = ram.boot;
        last.firmware_crc = ram.firmware_crc;
        if((ram.late_pc != 0u) && (ram.late_check == ~(ram.late_pc ^ ram.late_lr)))
        {
            last.pc = ram.late_pc;
            last.lr = ram.late_lr;
            last.detail = ram.late_waits_for;
            memcpy(last.task, ram.late_task, sizeof(last.task));
        }
        last_is_new = true;
    }
    if(last_is_new)
    {
        last.board = CRASH_BOARD_ECU;
        last.reset_flags = (uint8_t)(reset_cause >> 24u);
        (void)crash_log_append(flash, &last);
        if(crash_calls_valid(&ram.calls) && (ram.calls.sequence == ram.boot) && (ram.calls.count != 0u))
        {
            last_calls = ram.calls;
            crash_calls_seal(&last_calls, CRASH_BOARD_ECU, last.sequence);
            (void)crash_calls_append(flash, &last_calls);
        }
    }
    else if(crash_log_read(flash, 0u, &last))
    {
        (void)crash_calls_read(flash, last.sequence, &last_calls);
    }

    timeline_init(CRASH_BOARD_ECU, crash_image_crc(), !cold && ((reset_cause & RCC_CSR_IWDGRSTF) != 0u));

    ram.boot = run_ok ? (ram.boot + 1u) : 1u;
    if(!run_ok || cold) memset(&ram.times, 0, sizeof(ram.times));
    memset(&ram.record, 0, sizeof(ram.record));
    ram.record_check = 0u;
    ram.late_pc = 0u;
    ram.calls.crc = ~ram.calls.crc;
    ram.firmware_crc = crash_image_crc();
    ram.magic = CRASH_MAGIC;
    ecu_crash_alive(0u, false, 0u);
}

void ecu_crash_alive(uint32_t stuck_tasks, bool startup_fault, uint32_t now_ms)
{
    ram.alive_ms = now_ms;
    ram.stuck_tasks = stuck_tasks;
    ram.startup_fault = startup_fault ? 1u : 0u;
    ram.run_check = crc32(&ram, offsetof(crash_ram_t, run_check));
    keep();
}

/* Interrupt of late_timer.c. The error task refreshes the watchdog. */
TaskHandle_t late_timer_suspect(void)
{
    const uint32_t stuck = ram.stuck_tasks;
    return ((stuck & ECU_TASK_APPS) != 0u) ? app.apps_task :
           ((stuck & ECU_TASK_BSE) != 0u)  ? app.bse_task :
           ((stuck & ECU_TASK_BPPC) != 0u) ? app.bppc_task :
           ((stuck & ECU_TASK_RTD) != 0u)  ? app.rtd_task :
           ((stuck & ECU_TASK_CAN) != 0u)  ? app.canbus_task :
           ((stuck & ECU_TASK_COOL) != 0u) ? app.cool_task : app.error_task;
}

static void save_calls(TaskHandle_t task, uint32_t sp)
{
    ram.calls.count = call_stack_read(task, sp, ram.calls.address, CRASH_CALLS_MAX);
    crash_calls_seal(&ram.calls, CRASH_BOARD_ECU, ram.boot);
}

void late_timer_save(const late_place_t *place, TaskHandle_t task)
{
    ram.late_pc = (place != NULL) ? place->pc : 0u;
    ram.late_lr = (place != NULL) ? place->lr : 0u;
    ram.late_check = ~(ram.late_pc ^ ram.late_lr);
    const char *const name = (task != NULL) ? pcTaskGetName(task) : "";
    memset(ram.late_task, 0, sizeof(ram.late_task));
    for(size_t i = 0u; (i < (sizeof(ram.late_task) - 1u)) && (name[i] != '\0'); i++)
    {
        ram.late_task[i] = name[i];
    }
    ram.late_waits_for = late_timer_waits_for(task);
    if(place != NULL)
    {
        save_calls(task, place->sp);
        (void)timeline_freeze(TIMELINE_WATCHDOG, 0u);
    }
    else ram.calls.crc = ~ram.calls.crc;
    keep();
}

/* sp: where to look for the calls, 0: from here. */
static void stop(ecu_crash_reason_t reason, uint32_t pc, uint32_t lr, uint32_t detail,
                 const char *task, uint32_t sp)
{
    crash_record_t *const r = &ram.record;
    memset(r, 0, sizeof(*r));
    r->board = CRASH_BOARD_ECU;
    r->kind = CRASH_PANIC;
    r->reason = (uint8_t)reason;
    r->boot = ram.boot;
    r->uptime_ms = HAL_GetTick();
    r->pc = pc;
    r->lr = lr;
    r->cfsr = SCB->CFSR;
    r->hfsr = SCB->HFSR;
    r->stuck_tasks = ram.stuck_tasks;
    r->firmware_crc = ram.firmware_crc;
    r->detail = ((r->cfsr & SCB_CFSR_BFARVALID_Msk) != 0u) ? SCB->BFAR :
                ((r->cfsr & SCB_CFSR_MMARVALID_Msk) != 0u) ? SCB->MMFAR : detail;
    for(size_t i = 0u; (task != NULL) && (i < (sizeof(r->task) - 1u)) && (task[i] != '\0'); i++)
    {
        r->task[i] = task[i];
    }
    ram.record_check = crc32(r, sizeof(*r));
    const bool reset = crash_may_reset(&ram.times, r->uptime_ms);
    ram.calls.crc = ~ram.calls.crc;
    (void)timeline_freeze(TIMELINE_CRASH, (uint8_t)reason);
    keep(); /* a damaged stack may fault below: the record is safe already */
    save_calls((xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) ?
               xTaskGetCurrentTaskHandle() : NULL, sp);
    keep();
#if ECU_CRASH_DUMP
    crash_dump_save();
#endif
    if(reset) NVIC_SystemReset();
    /* The third crash within a minute waits for the watchdog. */
    for(;;)
    {
    }
}

static const char *running_task(void)
{
    return (xTaskGetSchedulerState() != taskSCHEDULER_NOT_STARTED) ? pcTaskGetName(NULL) : NULL;
}

void ecu_crash_exception(ecu_crash_reason_t reason, uintptr_t exc_return, uintptr_t msp)
{
    ecu_force_safe_outputs();
    __disable_irq();
#if ECU_CRASH_DUMP
    while(crash_dump_busy()) {}
#endif
    /* r0-r3, r12, lr, pc, xpsr: pushed by the CPU on the stack that was in use. */
    const uintptr_t sp = ((exc_return & 4u) != 0u) ? (uintptr_t)__get_PSP() : msp;
    const uint32_t *const frame = (const uint32_t *)sp;
    const bool readable = ((sp & 3u) == 0u) && (sp >= RAMDTCM_BASE) &&
        (sp <= (RAMDTCM_BASE + (512u * 1024u) - 32u)) &&
        ((SCB->CFSR & (SCB_CFSR_MSTKERR_Msk | SCB_CFSR_STKERR_Msk)) == 0u);
    late_place_t place = {0};
    (void)late_timer_frame(readable ? sp : 0u, (uint32_t)exc_return, &place);
    stop(reason, readable ? frame[6] : 0u, readable ? frame[5] : 0u, 0u, running_task(), place.sp);
}

__attribute__((noinline)) void ecu_crash_assert(uint32_t line)
{
    const uint32_t pc = (uint32_t)(uintptr_t)__builtin_return_address(0);
    ecu_force_safe_outputs();
    __disable_irq();
    stop(ECU_CRASH_ASSERT, pc, 0u, line, running_task(), 0u);
}

__attribute__((noinline)) void ecu_crash_stop(ecu_crash_reason_t reason, const char *task)
{
    const uint32_t pc = (uint32_t)(uintptr_t)__builtin_return_address(0);
    ecu_force_safe_outputs();
    __disable_irq();
    /* The scheduler finds a stack overflow after it saved the task. */
    late_place_t place = {0};
    if(reason == ECU_CRASH_STACK_OVERFLOW) (void)late_timer_waiting(xTaskGetCurrentTaskHandle(), &place);
    stop(reason, pc, 0u, 0u, task, place.sp);
}

bool ecu_crash_last(crash_record_t *out, bool *is_new)
{
    *out = last;
    *is_new = last_is_new;
    return last.kind != (uint8_t)CRASH_NONE;
}

uint32_t ecu_crash_run(void) { return ram.boot; }

bool ecu_crash_last_calls(crash_calls_t *out)
{
    *out = last_calls;
    return last_calls.count != 0u;
}

void ecu_crash_calls_text(const crash_calls_t *calls, char *out, size_t size)
{
    int used = snprintf(out, size, "number=%lu calls=", (unsigned long)calls->sequence);
    for(uint32_t i = 0u; (i < calls->count) && (i < CRASH_CALLS_MAX); i++)
    {
        if((used < 0) || ((size_t)used >= size)) return;
        used += snprintf(&out[used], size - (size_t)used, "%s0x%08lX", (i != 0u) ? "/" : "",
                         (unsigned long)calls->address[i]);
    }
}

void ecu_crash_text(const crash_record_t *r, char *out, size_t size)
{
    char task[sizeof(r->task)];
    memcpy(task, r->task, sizeof(task));
    task[sizeof(task) - 1u] = '\0';
    for(char *c = task; *c != '\0'; c++)
    {
        if((*c < ' ') || (*c > '~') || (*c == ',')) *c = '_';
        if(*c == ' ') *c = '_';
    }
    (void)snprintf(out, size,
        "board=%s number=%lu kind=%s reason=%u boot=%lu up_ms=%lu stuck=0x%08lX pc=0x%08lX "
        "lr=0x%08lX cfsr=0x%08lX fw=0x%08lX detail=0x%08lX reset=0x%02X task=%s",
        (r->board == CRASH_BOARD_AMS) ? "AMS" : "ECU", (unsigned long)r->sequence,
        (r->kind == (uint8_t)CRASH_WATCHDOG) ? "watchdog" : "crash", (unsigned)r->reason,
        (unsigned long)r->boot, (unsigned long)r->uptime_ms, (unsigned long)r->stuck_tasks,
        (unsigned long)r->pc, (unsigned long)r->lr, (unsigned long)r->cfsr,
        (unsigned long)r->firmware_crc, (unsigned long)r->detail, (unsigned)r->reset_flags,
        (task[0] != '\0') ? task : "-");
}
