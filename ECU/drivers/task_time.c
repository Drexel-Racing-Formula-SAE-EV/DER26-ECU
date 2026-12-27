/* task_time.c - see task_time.h. Author: Mahad Faisal* (2026) */
#include "drivers/task_time.h"

#include <stddef.h>

#include "shared/diag/fpu_flags.h"
#include "shared/diag/task_wait.h"
#include "main.h"

#define TASKS 16u

static const void *seen_task[TASKS];
static task_time_t time[TASKS];
static uint32_t last;       /* DWT->CYCCNT, started by stm32f767_cycle_counter_init() */

void task_time_switch_out(const void *task, volatile uint32_t *top)
{
    const uint32_t now = DWT->CYCCNT;
    const uint32_t ran = now - last;
    last = now;
    for(uint32_t i = 0u; i < TASKS; i++)
    {
        if((seen_task[i] == task) || (seen_task[i] == NULL))
        {
            /* Before the very first one the counter ran without a task. */
            if(seen_task[0] != NULL)
            {
                time[i].cycles += ran;
                if(ran > time[i].longest) time[i].longest = ran;
            }
            seen_task[i] = task;
            break;
        }
    }
    fpu_flags_switch_out(task, top);
}

bool task_time_get(const void *task, task_time_t *out)
{
    for(uint32_t i = 0u; i < TASKS; i++)
    {
        if((seen_task[i] == task) && (task != NULL))
        {
            *out = time[i];
            return true;
        }
    }
    return false;
}

uint32_t task_wait_job_cycles(void)
{
    task_time_t own = {0};
    taskENTER_CRITICAL();
    (void)task_time_get(xTaskGetCurrentTaskHandle(), &own);
    const uint32_t cycles = own.cycles + (DWT->CYCCNT - last);
    taskEXIT_CRITICAL();
    return cycles;
}
