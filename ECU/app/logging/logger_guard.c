/* logger_guard.c - see logger_guard.h. Author: Mahad Faisal* (2026) */
#include "app/logging/logger_guard.h"

#if ECU_LOGGER_CONTAINED

#include <stddef.h>
#include <string.h>

#include "app/app.h"
#include "app/logging/log_feed.h"
#include "shared/diag/task_wait.h"
#include "main.h"
#include "queue.h"
#include "timers.h"
#include "event_groups.h"
#include "stream_buffer.h"
#include "mpu_prototypes.h"

#ifndef LOGGER_GUARD_SPI_BASE
#define LOGGER_GUARD_SPI_BASE SPI6_BASE
#define LOGGER_GUARD_SPI_BYTES 1024u
#define LOGGER_GUARD_CS_BASE  GPIOG_BASE
#endif

static logger_guard_fault_t last;

bool logger_guard_fault(logger_guard_fault_t *out)
{
    if(out != NULL) *out = last;
    return last.faults != 0u;
}

/* From the linker script: the logger's own data, which follows its stack in 16 KB, and the
 * kernel's data. */
extern uint8_t _slogger[], _elogger[], _silogger[];
extern uint8_t __privileged_data_start__[], __privileged_data_end__[], _siprivileged[];
extern uint8_t __SRAM_segment_start__[], __SRAM_segment_end__[];

static StackType_t stack[LOGGER_GUARD_STACK_WORDS] __attribute__((section(".logger_stack"), aligned(32)));
static PRIVILEGED_DATA StaticTask_t tcb;
static TaskHandle_t handle;     /* number of the task in the kernel's pool */
static TaskFunction_t code;
static void (*make_empty)(void);
static void *argument;

static enum { RUNS, PARKED, WAITS, START_IT, OFF } volatile state;
static uint32_t parked_ms, restarts;

#define FEED_STACK_WORDS 768u
static StaticTask_t feed_tcb;
static StackType_t feed_stack[FEED_STACK_WORDS];

/* That kernel port does not bring the memory of its own two tasks. */
void vApplicationGetIdleTaskMemory(StaticTask_t **task, StackType_t **task_stack, configSTACK_DEPTH_TYPE *words)
{
    static StaticTask_t idle_tcb;
    static StackType_t idle_stack[configMINIMAL_STACK_SIZE];
    *task = &idle_tcb;
    *task_stack = idle_stack;
    *words = configMINIMAL_STACK_SIZE;
}
#if configUSE_TIMERS
void vApplicationGetTimerTaskMemory(StaticTask_t **task, StackType_t **task_stack, configSTACK_DEPTH_TYPE *words)
{
    static StaticTask_t timer_tcb;
    static StackType_t timer_stack[configTIMER_TASK_STACK_DEPTH];
    *task = &timer_tcb;
    *task_stack = timer_stack;
    *words = configTIMER_TASK_STACK_DEPTH;
}
#endif

void logger_guard_load(void)
{
    memcpy(__privileged_data_start__, _siprivileged, (size_t)(__privileged_data_end__ - __privileged_data_start__));
    memcpy(_slogger, _silogger, (size_t)(_elogger - _slogger));
}

/* The kernel opens all peripherals to every task with region 4. Take it for the write
 * protection of the fast code instead, which the kernel has overwritten: 16 KB from
 * address 0, without the first 2 KB (the ordinary RAM at address 0, fast_code.h). */
static void protect_fast_code(void)
{
    taskENTER_CRITICAL();
    MPU->RNR = 4u;
    MPU->RASR = 0u;
#ifdef FAST_CODE_ITCM
    MPU->RBAR = 0u;
    MPU->RASR = (6u << MPU_RASR_AP_Pos) | MPU_RASR_C_Msk | (1u << MPU_RASR_SRD_Pos) |
                (13u << MPU_RASR_SIZE_Pos) | MPU_RASR_ENABLE_Msk;
#endif
    __DSB();
    __ISB();
    taskEXIT_CRITICAL();
}

#define DEVICE ((5UL << MPU_RASR_B_Pos))    /* S and B */
static bool create(void)
{
    const TaskParameters_t task = {
        .pvTaskCode = code, .pcName = "SD logger", .usStackDepth = LOGGER_GUARD_STACK_WORDS,
        .pvParameters = argument, .uxPriority = LOGGER_PRIO, .puxStackBuffer = stack,
        .xRegions = {
            {__SRAM_segment_start__, (uint32_t)(__SRAM_segment_end__ - __SRAM_segment_start__),
             portMPU_REGION_PRIVILEGED_READ_WRITE_UNPRIV_READ_ONLY | portMPU_REGION_EXECUTE_NEVER |
             (configTEX_S_C_B_SRAM << MPU_RASR_B_Pos)},
            {(void *)LOGGER_GUARD_SPI_BASE, LOGGER_GUARD_SPI_BYTES, portMPU_REGION_READ_WRITE | portMPU_REGION_EXECUTE_NEVER | DEVICE},
            {(void *)LOGGER_GUARD_CS_BASE, 1024u, portMPU_REGION_READ_WRITE | portMPU_REGION_EXECUTE_NEVER | DEVICE},
        },
        .pxTaskBuffer = &tcb };
    /* Through the wrapper: only then the logger's own calls find the task. It is granted
     * itself and nothing else; it uses no queue, mutex or notification. */
    return MPU_xTaskCreateRestrictedStatic(&task, &handle) == pdPASS;
}

static void feed_task(void *arg)
{
    protect_fast_code();
    TickType_t last_cycle = xTaskGetTickCount();
    for(;;)
    {
        log_feed_step((const app_data_t *)arg, HAL_GetTick());
        log_feed_publish((const app_data_t *)arg);
        if(state == START_IT)
        {
            /* Here and not in the error task: filling its memory takes longer than the pedal
             * task should wait. */
            memcpy(_slogger, _silogger, (size_t)(_elogger - _slogger));
            make_empty();
            restarts++;
            state = RUNS;
            if(!create()) state = OFF;
        }
        (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(20u));
    }
}

TaskHandle_t logger_guard_start(TaskFunction_t logger, void (*empty)(void), void *app)
{
    code = logger;
    make_empty = empty;
    argument = app;
    if((xTaskCreateStatic(feed_task, "Log feed", FEED_STACK_WORDS, app, LOGGER_PRIO | portPRIVILEGE_BIT,
                          feed_stack, &feed_tcb) == NULL) || !create())
    {
        state = OFF;
        return NULL;
    }
    return (TaskHandle_t)&tcb;
}

bool logger_guard_off(void) { return state == OFF; }

void logger_guard_poll(uint32_t now)
{
    if(state == PARKED)
    {
        MPU_vTaskDelete(handle);
        parked_ms = now;
        state = (restarts < LOGGER_GUARD_RESTARTS) ? WAITS : OFF;
    }
    else if((state == WAITS) && ((uint32_t)(now - parked_ms) >= LOGGER_GUARD_RESTART_MS))
    {
        state = START_IT;
    }
}

/* In the logger's place, until the error task takes it away. */
static void parked(void)
{
    for(;;) {}
}

/* True: it was the logger, outside of a kernel call. No kernel calls here. */
__attribute__((used)) uint32_t logger_guard_take(uint32_t exc_return)
{
    extern void *volatile pxCurrentTCB;
    const bool thread = (exc_return & 8u) != 0u;
    /* A kernel call runs with privileges, also for the logger. */
    if(!thread || (pxCurrentTCB != (void *)&tcb) || ((__get_CONTROL() & 1u) == 0u) || (state != RUNS)) return 0u;

    const uint32_t cfsr = SCB->CFSR;
    const uint32_t sp = __get_PSP();
    const bool frame = ((cfsr & (SCB_CFSR_MSTKERR_Msk | SCB_CFSR_STKERR_Msk)) == 0u) && ((sp & 3u) == 0u) &&
                       (sp >= (uint32_t)stack) && (sp <= ((uint32_t)stack + sizeof(stack) - 32u));
    last.faults++;
    last.pc = frame ? ((const uint32_t *)sp)[6] : 0u;
    last.address = ((cfsr & SCB_CFSR_MMARVALID_Msk) != 0u) ? SCB->MMFAR :
                   ((cfsr & SCB_CFSR_BFARVALID_Msk) != 0u) ? SCB->BFAR : 0u;
    last.cfsr = cfsr;
    last.ms = HAL_GetTick();
    memcpy(last.task, "SD logger", 10u);
    SCB->CFSR = cfsr;
    FPU->FPCCR &= ~FPU_FPCCR_LSPACT_Msk;        /* its registers would go to the old stack */

    uint32_t *const fresh = &stack[LOGGER_GUARD_STACK_WORDS - 8u];
    memset(fresh, 0, 32u);
    fresh[6] = (uint32_t)parked & ~1u;
    fresh[7] = 0x01000000u;
    __set_PSP((uint32_t)fresh);
    state = PARKED;
    __DSB();
    return 0xFFFFFFFDu;
}

/* With the stack and LR as the CPU left them, on to the handler of today. */
#define GUARDED(name, normal)                                                                  \
    __attribute__((naked)) void name(void)                                                     \
    {                                                                                          \
        __asm volatile("push {r4, lr}\n mov r0, lr\n bl logger_guard_take\n pop {r4, lr}\n"    \
                       "cmp r0, #0\n it ne\n bxne r0\n b " #normal "\n");                      \
    }
GUARDED(MemManage_Handler, ecu_mem_manage_fault)
GUARDED(BusFault_Handler, ecu_bus_fault)
GUARDED(UsageFault_Handler, ecu_usage_fault)
#endif
