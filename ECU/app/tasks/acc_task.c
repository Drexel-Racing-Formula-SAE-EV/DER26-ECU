/**
 * @file acc_task.c
 * @author Mahad Faisal* (2026 changes)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief
 * @version 0.1
 * @date 2024-02-19
 *
 * @copyright Copyright (c) 2023
 *
 */

#include "main.h"
#include "app/tasks/acc_task.h"
#include "board/i2c2_bus.h"
#include "drivers/task_wait.h"

/**
 * @brief Actual ACC task function
 *
 * @param arg App_data struct pointer converted to void pointer
 */
void acc_task_fn(void *arg);

#define ACC_RETRY_MS 1000u

static StaticTask_t acc_task_tcb;
static StackType_t acc_task_stack[ECU_STACK_ACC_WORDS];
static TaskHandle_t acc_task_handle = NULL;

TaskHandle_t acc_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(acc_task_handle == NULL)
    {
        acc_task_handle = xTaskCreateStatic(acc_task_fn,
            "ACC task", ECU_STACK_ACC_WORDS, (void *)data, ACC_PRIO | portPRIVILEGE_BIT,
            acc_task_stack, &acc_task_tcb);
    }
    return acc_task_handle;
}

void acc_task_fn(void *arg)
{
    app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }
    mpu6050_t *mpu6050 = &data->board.mpu6050;
    int ret = 0;

    TickType_t last_cycle = xTaskGetTickCount();
    for(;;)
    {

        ret = mpu6050_read(mpu6050);
        if(ret) data->acc_fault = true;
        else data->acc_fault = false;
        if(ret && i2c2_bus_free(data->board.stm32f767.hi2c2))
        {
            data->acc_bus_freed++;
            board_accelerometer_init(&data->board);
        }

        /* A read on a bad bus lasts as long as the period: without this sleep the task
         * would never wait. */
        if(ret)
        {
            osDelay(ACC_RETRY_MS);
            last_cycle = xTaskGetTickCount();
        }
        else (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / ACC_FREQ));
    }
}
