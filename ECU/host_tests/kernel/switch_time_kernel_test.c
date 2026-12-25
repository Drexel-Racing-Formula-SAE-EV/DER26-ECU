/*
 * switch_time_kernel_test.c - what the kernel port with memory protection costs. The same
 * test runs on both ports. The emulator counts instructions, not cycles of the board: 32 ns
 * each. Author: Mahad Faisal* (2026)
 */
#include <string.h>

#include "kernel_test.h"
#include "semphr.h"

#define STACK 256u
#define ROUNDS 2000u
#define TASK(name) static StaticTask_t name##_tcb; static StackType_t name##_stack[STACK]; static TaskHandle_t name
#define START(name, priority) name = xTaskCreateStatic(name##_fn, #name, STACK, NULL, (priority) | portPRIVILEGE_BIT, name##_stack, &name##_tcb)
TASK(other); TASK(high); TASK(steady); TASK(judge);
static StaticSemaphore_t sem_memory;
static SemaphoreHandle_t sem;
static volatile bool yielding;
static volatile uint32_t loops;

TaskHandle_t late_timer_suspect(void) { return NULL; }

/* Uses the floating-point unit, as the pedal task does. */
static volatile float number = 1.0f;
static void other_fn(void *arg)
{
    (void)arg;
    for(;;)
    {
        number = number * 1.5f;
        if(yielding) { taskYIELD(); }
        else { vTaskDelay(1u); }
    }
}
static void high_fn(void *arg) { (void)arg; for(;;) (void)xSemaphoreTake(sem, portMAX_DELAY); }
static void steady_fn(void *arg) { TickType_t last = xTaskGetTickCount(); (void)arg; for(;;) { vTaskDelayUntil(&last, 1u); number = number + 1.0f; } }

static uint32_t instructions(uint32_t start) { return (uint32_t)(((uint64_t)(DWT->CYCCNT - start) * 40u) / 32u); }

static void judge_fn(void *arg)
{
    (void)arg;
    vTaskDelay(2u);
    yielding = true;
    uint32_t start = DWT->CYCCNT;
    for(uint32_t i = 0u; i < ROUNDS; i++) { number = number * 0.5f; taskYIELD(); }
    print_number("  instructions per task switch ", instructions(start) / (2u * ROUNDS));
    yielding = false;
    vTaskDelay(2u);

    start = DWT->CYCCNT;
    for(uint32_t i = 0u; i < ROUNDS; i++) (void)xSemaphoreGive(sem);
    print_number("  instructions to wake a higher task and come back ", instructions(start) / ROUNDS);

    /* What 1,000 ticks and 2,000 starts of tasks leave for others. */
    vTaskPrioritySet(NULL, 1u);
    const TickType_t end = xTaskGetTickCount() + 1000u;
    while((int32_t)(end - xTaskGetTickCount()) > 0) loops++;
    print_number("  loops of a task below in one second ", loops);
    finish(0);
}

#if ECU_LOGGER_CONTAINED
/* As app/logging/logger_guard.c does it. */
void vApplicationGetIdleTaskMemory(StaticTask_t **task, StackType_t **task_stack, configSTACK_DEPTH_TYPE *words)
{
    static StaticTask_t idle_tcb;
    static StackType_t idle_stack[configMINIMAL_STACK_SIZE];
    *task = &idle_tcb; *task_stack = idle_stack; *words = configMINIMAL_STACK_SIZE;
}
void vApplicationGetTimerTaskMemory(StaticTask_t **task, StackType_t **task_stack, configSTACK_DEPTH_TYPE *words)
{
    static StaticTask_t timer_tcb;
    static StackType_t timer_stack[configTIMER_TASK_STACK_DEPTH];
    *task = &timer_tcb; *task_stack = timer_stack; *words = configTIMER_TASK_STACK_DEPTH;
}
static void load(void)
{
    extern uint8_t __privileged_data_start__[], __privileged_data_end__[], _siprivileged[];
    memcpy(__privileged_data_start__, _siprivileged, (size_t)(__privileged_data_end__ - __privileged_data_start__));
}
#else
static void load(void) {}
#endif

void run_tests(void)
{
    load();
    sem = xSemaphoreCreateBinaryStatic(&sem_memory);
    START(other, 3u); START(high, 5u); START(steady, 6u); START(judge, 3u);
}
