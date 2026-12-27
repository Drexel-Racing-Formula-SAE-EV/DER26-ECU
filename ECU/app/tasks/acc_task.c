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

#include <math.h>

#include "main.h"
#include "app/logging/ecu_data_logger.h"
#include "app/tasks/acc_task.h"
#include "board/i2c2_bus.h"
#include "shared/diag/task_wait.h"
#include "shared/can/ams_ecu_messages.h"

/**
 * @brief Actual ACC task function
 *
 * @param arg App_data struct pointer converted to void pointer
 */
void acc_task_fn(void *arg);

#define ACC_RETRY_MS 1000u
#define ACC_EMPTY_MS 100u   /* only reads without a sample for so long: the sensor has stopped */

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

/* Every sample goes to the raw log, in the form of the ECU's messages for a logger. */
static void log_sample(const app_data_t *data, uint32_t ms)
{
    const mpu6050_t *const s = &data->board.mpu6050;
    const can_ecu_acceleration_t acceleration = {
        .x = (int16_t)lrintf(s->x_acc * 1000.0f), .y = (int16_t)lrintf(s->y_acc * 1000.0f),
        .z = (int16_t)lrintf(s->z_acc * 1000.0f), .temperature = (int16_t)lrintf(s->temp * 10.0f) };
    const can_ecu_rotation_t rotation = {
        .x = (int16_t)lrintf(s->x_gyro * 10.0f), .y = (int16_t)lrintf(s->y_gyro * 10.0f),
        .z = (int16_t)lrintf(s->z_gyro * 10.0f),
        .bus_freed = (uint16_t)((data->acc_bus_freed > UINT16_MAX) ? UINT16_MAX : data->acc_bus_freed) };
    uint8_t payload[8];
    can_ecu_acceleration_pack(&acceleration, payload);
    ecu_data_logger_own(CAN_ID_ECU_ACCELERATION, payload, ms);
    can_ecu_rotation_pack(&rotation, payload);
    ecu_data_logger_own(CAN_ID_ECU_ROTATION, payload, ms);
}

typedef struct
{
    bool running;           /* the FIFO */
    bool empty;             /* no sample in the last read, */
    uint32_t empty_ms;      /* and none since this one */
    uint32_t sample_ms;     /* time of the last sample */
} acc_fifo_t;

/* False: no sample for too long. */
static bool no_sample_yet(acc_fifo_t *fifo, uint32_t now)
{
    if(!fifo->empty) fifo->empty_ms = now;
    fifo->empty = true;
    return (uint32_t)(now - fifo->empty_ms) < ACC_EMPTY_MS;
}

/* All samples that wait in the sensor. Not 0: the sensor does not answer or has stopped. */
static int take_samples(app_data_t *data, acc_fifo_t *fifo)
{
    mpu6050_t *const mpu6050 = &data->board.mpu6050;
    uint16_t bytes = 0u;
    int ret;
    if(!fifo->running)
    {
        ret = mpu6050_fifo_start(mpu6050);
        if(ret) return ret;
        fifo->running = true;
        fifo->sample_ms = HAL_GetTick();
        return 0;
    }
    ret = mpu6050_fifo_count(mpu6050, &bytes);
    /* Part of a sample: the sensor was writing it, or a noise pulse made it lose its place. */
    if(!ret && ((bytes % MPU6050_SAMPLE_BYTES) != 0u)) ret = mpu6050_fifo_count(mpu6050, &bytes);
    if(ret) return ret;
    const uint32_t now = HAL_GetTick();
    if((bytes >= MPU6050_FIFO_BYTES) || ((bytes % MPU6050_SAMPLE_BYTES) != 0u))
    {
        fifo->running = false;
        return no_sample_yet(fifo, now) ? 0 : HAL_ERROR;
    }
    const uint32_t waiting = bytes / MPU6050_SAMPLE_BYTES;
    if(waiting == 0u) return no_sample_yet(fifo, now) ? 0 : HAL_ERROR;
    fifo->empty = false;
    for(uint32_t left = waiting; left > 0u; left--)
    {
        ret = mpu6050_fifo_read(mpu6050);
        if(ret) return ret;
        /* Evenly spaced, until the sensor's own clock is a sample away from the ECU's. */
        const uint32_t measured = now - ((left - 1u) * MPU6050_SAMPLE_MS);
        fifo->sample_ms += MPU6050_SAMPLE_MS;
        const int32_t off = (int32_t)(measured - fifo->sample_ms);
        if((off > (int32_t)MPU6050_SAMPLE_MS) || (off < -(int32_t)MPU6050_SAMPLE_MS)) fifo->sample_ms = measured;
        log_sample(data, fifo->sample_ms);
    }
    return 0;
}

void acc_task_fn(void *arg)
{
    app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }
    acc_fifo_t fifo = {0};

    TickType_t last_cycle = xTaskGetTickCount();
    for(;;)
    {
        const int ret = take_samples(data, &fifo);
        data->acc_fault = ret != 0;
        if(!ret)
        {
            (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / ACC_FREQ));
            continue;
        }
        if(i2c2_bus_free(data->board.stm32f767.hi2c2)) data->acc_bus_freed++;
        /* A read on a bad bus lasts longer than the period: without this sleep the task
         * would never wait. */
        osDelay(ACC_RETRY_MS);
        board_accelerometer_init(&data->board);
        fifo = (acc_fifo_t){0};
        last_cycle = xTaskGetTickCount();
    }
}
