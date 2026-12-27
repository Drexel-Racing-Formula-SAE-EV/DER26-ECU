/*
 * task_time.h - processor time of each task, for the log.
 * Author: Mahad Faisal* (2026)
 */
#ifndef TASK_TIME_H
#define TASK_TIME_H
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    uint32_t cycles;        /* since the start, wraps; interrupts included */
    uint32_t longest;       /* cycles without a break, since the start */
} task_time_t;

/* traceTASK_SWITCHED_OUT() of the scheduler. Also reads the task's FPU flags,
 * fpu_flags.h, so that the scheduler in the full fast RAM makes only one call. */
void task_time_switch_out(const void *task, volatile uint32_t *top);
/* False: not run yet. */
bool task_time_get(const void *task, task_time_t *out);
/* task_wait_job_cycles() of shared/diag/task_wait.h is here too. */
#endif
