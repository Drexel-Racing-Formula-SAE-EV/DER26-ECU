/**
* @file bppc_task.c
* @author Mahad Faisal* (2026 changes)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief
* @version 0.1
* @date 2023-09-28
*
* @copyright Copyright (c) 2023
*
*/

#include "app/tasks/bppc_task.h"
#include "main.h"
#include "config/ecu_config.h"
#include "shared/diag/task_wait.h"

/**
* @brief Actual BPPC task function
*
* @param arg App_data struct pointer converted to void pointer
*/
void bppc_task_fn(void *arg);

static StaticTask_t bppc_task_tcb;
static StackType_t bppc_task_stack[ECU_STACK_BPPC_WORDS];
static TaskHandle_t bppc_task_handle = NULL;

TaskHandle_t bppc_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(bppc_task_handle == NULL)
    {
        bppc_task_handle = xTaskCreateStatic(bppc_task_fn,
            "BPPC task", ECU_STACK_BPPC_WORDS, (void *)data, BPPC_PRIO | portPRIVILEGE_BIT,
            bppc_task_stack, &bppc_task_tcb);
    }
    return bppc_task_handle;
}

void bppc_task_fn(void *arg)
{
    app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }
	   
    uint32_t entry;
	bool brakesEnganged = false;
	bool throttleEngaged = false;
	bool throttleReleased = true;
	uint32_t bad_samples = 0u;

	TickType_t last_cycle = xTaskGetTickCount();
	for(;;)
	{
		entry = osKernelGetTickCount();
		data->bppc_heartbeat_tick = entry;

		// EV.4.7.1 (2024)
		brakesEnganged   = (data->brake > BPPC_BSE_THRESH);
		throttleEngaged  = (data->throttle > BPPC_APPS_H_THRESH);
		throttleReleased = (data->throttle < BPPC_APPS_L_THRESH) && !data->pedal_unproven;

		bad_samples = (brakesEnganged && throttleEngaged) ? (bad_samples + 1u) : 0u;

		if(data->bppc_fault)
		{
			// EV.4.7.2 (2024)
			if(throttleReleased)
			{
				data->bppc_fault = false;
//				set_ecu_ok(1);
			}
		}
		else if(bad_samples >= ECU_BPPC_SAMPLES)
		{
			// EV.4.7.2 (2024)
			data->bppc_fault = true;
//			set_ecu_ok(0);
		}

		(void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / BPPC_FREQ));
	}
}
