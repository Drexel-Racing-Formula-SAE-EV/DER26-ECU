/* side_task_guard.c - see side_task_guard.h. Author: Mahad Faisal* (2026) */
#include "app/tasks/side_task_guard.h"

#include "drivers/task_time.h"
#include "main.h"

#define PERIOD_MS 100u
#define SAMPLES   10u       /* one second */

void side_task_guard_poll(app_data_t *data, uint32_t now_ms)
{
    static uint32_t cycles[SIDE_TASKS][SAMPLES];    /* the counter of each task, wraps */
    static uint32_t last_ms, count;
    const TaskHandle_t task[SIDE_TASKS] = {
        [SIDE_TASK_CLI] = data->cli_task, [SIDE_TASK_ACC] = data->acc_task,
        [SIDE_TASK_DASHBOARD] = data->dashboard_task, [SIDE_TASK_LOGGER] = data->logger_task };

    const uint32_t passed_ms = now_ms - last_ms;
    if(passed_ms < PERIOD_MS) return;
    last_ms = now_ms;
    /* The scheduler was stopped, for example by an update: that was no task's fault. */
    if(passed_ms > (2u * PERIOD_MS)) count = 0u;

    const uint32_t at = count % SAMPLES;
    for(uint32_t i = 0u; i < (uint32_t)SIDE_TASKS; i++)
    {
        task_time_t time = {0};
        if(!task_time_get(task[i], &time)) continue;
        const uint32_t used = time.cycles - cycles[i][at];
        cycles[i][at] = time.cycles;
        if((count >= SAMPLES) && (used > (SIDE_TASK_LIMIT_MS * (SystemCoreClock / 1000u))) &&
           ((data->side_tasks_stopped & (1u << i)) == 0u))
        {
            vTaskSuspend(task[i]);
            data->side_tasks_stopped |= (uint8_t)(1u << i);
        }
    }
    count++;
}
