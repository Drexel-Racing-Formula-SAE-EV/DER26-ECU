/**
* @file dashboard_task.c
* @author Mahad Faisal* (2026 changes)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief
* @version 0.1
* @date 2023-09-28
*
* @copyright Copyright (c) 2023
*
*/
#include <stdio.h>

#include "app/tasks/dashboard_task.h"
#include "app/logging/ecu_data_logger.h"
#include "main.h"
#include "shared/diag/task_wait.h"

#define NEWLINE "\r\n"

/**
* @brief Actual Dashboard task function
*
* @param arg App_data struct pointer converted to void pointer
*/
void dashboard_task_fn(void *arg);

static StaticTask_t dashboard_task_tcb;
static StackType_t dashboard_task_stack[ECU_STACK_DASH_WORDS];
static TaskHandle_t dashboard_task_handle = NULL;

TaskHandle_t dashboard_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(dashboard_task_handle == NULL)
    {
        dashboard_task_handle = xTaskCreateStatic(dashboard_task_fn,
            "Dashboard task", ECU_STACK_DASH_WORDS, (void *)data, DASH_PRIO | portPRIVILEGE_BIT,
            dashboard_task_stack, &dashboard_task_tcb);
    }
    return dashboard_task_handle;
}

void dashboard_task_fn(void *arg)
{
    app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }
    dashboard_t *dash = &data->board.dashboard;
    HAL_StatusTypeDef ret;

	TickType_t last_cycle = xTaskGetTickCount();
	for(;;)
	{
		
		ret = HAL_OK;
		snprintf(dash->line, DASH_LINESZ, "throttle %d" NEWLINE, data->throttle);
		ret |= dashboard_write(dash, dash->line);
		snprintf(dash->line, DASH_LINESZ, "brake %d" NEWLINE, data->brake);
		ret |= dashboard_write(dash, dash->line);
		snprintf(dash->line, DASH_LINESZ, "rtd %d" NEWLINE, data->rtd_mode);
		ret |= dashboard_write(dash, dash->line);
		snprintf(dash->line, DASH_LINESZ, "bms_fail %d" NEWLINE, data->bms_fail);
		ret |= dashboard_write(dash, dash->line);
		snprintf(dash->line, DASH_LINESZ, "imd_fail %d" NEWLINE, data->imd_fail);
		ret |= dashboard_write(dash, dash->line);
		snprintf(dash->line, DASH_LINESZ, "ecu_fault %d" NEWLINE, data->hard_fault);
		ret |= dashboard_write(dash, dash->line);
		/* 1: nothing reached the SD card for 3 s. The car drives on. */
		snprintf(dash->line, DASH_LINESZ, "sd_warn %d" NEWLINE,
		         ecu_data_logger_card_ok(HAL_GetTick()) ? 0 : 1);
		ret |= dashboard_write(dash, dash->line);
		// TODO: add rest of metrics after testing
		data->dashboard_fault = (ret != HAL_OK);

		(void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / DASH_FREQ));
	}
}
