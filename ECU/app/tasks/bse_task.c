/**
* @file bse_task.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief
* @version 0.1
* @date 2023-8-15
*
* @copyright Copyright (c) 2023
*
*/

#include "app/tasks/bse_task.h"
#include "main.h"
#include "logic/faults/elapsed_fault_timer.h"
#include "shared/diag/task_wait.h"
#include <math.h>

#define ADC3_MUTEX_TIMEOUT_MS 10u

/**
* @brief Actual BSE task function
*
* @param arg App_data struct pointer converted to void pointer
*/
void bse_task_fn(void *arg);

static StaticTask_t bse_task_tcb;
static StackType_t bse_task_stack[ECU_STACK_BSE_WORDS];
static TaskHandle_t bse_task_handle = NULL;

TaskHandle_t bse_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(bse_task_handle == NULL)
    {
        bse_task_handle = xTaskCreateStatic(bse_task_fn,
            "BSE task", ECU_STACK_BSE_WORDS, (void *)data, BSE_PRIO | portPRIVILEGE_BIT,
            bse_task_stack, &bse_task_tcb);
    }
    return bse_task_handle;
}

/* An unreadable or out-of-range sample gets the same 90 ms as a sensor split.
 * The last good brake value stands until then; after that it reads zero, the
 * brake light comes on and the fault cuts torque. */
static void note_bad_sample(app_data_t *data, ecu_elapsed_fault_timer_t *timer,
                            uint32_t now)
{
    data->rtd_brake_applied = false;
    if(ecu_elapsed_fault_timer_update(timer, true, now, ECU_BSE_IMPLAUSIBILITY_LIMIT_MS))
    {
        data->bse_fault = true;
        data->bse_warning = true;
        data->brake = 0;
        set_brakelight(true);
    }
}

void bse_task_fn(void *arg)
{
    app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }
    pressure_sensor_t *bse1 = &data->board.bse1;
    pressure_sensor_t *bse2 = &data->board.bse2;
#if ECU_BSE_MISMATCH_WARN_ONLY
    ecu_elapsed_fault_timer_t warning_timer = {0};
#endif
    bool adc_ok;
    uint32_t entry;
    ecu_elapsed_fault_timer_t plausibility_timer = {0};

    TickType_t last_cycle = xTaskGetTickCount();
    for(;;)
    {
        entry = osKernelGetTickCount();
        data->bse_heartbeat_tick = entry;

        if(lock_wait_acquire(&data->adc3_wait, data->board.stm32f767.adc3_mutex,
                             ADC3_MUTEX_TIMEOUT_MS) == osOK)
        {
            adc_ok = ((stm32f767_adc_switch_channel(bse1->handle, bse1->channel) == HAL_OK) &&
                      (stm32f767_adc_read_checked(bse1->handle, &bse1->count) == HAL_OK) &&
                      (stm32f767_adc_switch_channel(bse2->handle, bse2->channel) == HAL_OK) &&
                      (stm32f767_adc_read_checked(bse2->handle, &bse2->count) == HAL_OK));
            osMutexRelease(data->board.stm32f767.adc3_mutex);
            if(!adc_ok)
            {
                note_bad_sample(data, &plausibility_timer, entry);
                (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / BSE_FREQ));
                continue;
            }
        }
        else
        {
            note_bad_sample(data, &plausibility_timer, entry);
            (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / BSE_FREQ));
            continue;
        }

        /* Diagnostics only: record the sweep range for characterization. */
        if(data->bse_sweep_reset_requested || !data->bse_sweep_valid)
        {
            data->bse1_count_min = data->bse1_count_max = bse1->count;
            data->bse2_count_min = data->bse2_count_max = bse2->count;
            data->bse_sweep_reset_requested = false;
            data->bse_sweep_valid = true;
        }
        if(bse1->count < data->bse1_count_min) data->bse1_count_min = bse1->count;
        if(bse1->count > data->bse1_count_max) data->bse1_count_max = bse1->count;
        if(bse2->count < data->bse2_count_min) data->bse2_count_min = bse2->count;
        if(bse2->count > data->bse2_count_max) data->bse2_count_max = bse2->count;

#if ECU_BSE_MISMATCH_WARN_ONLY && ECU_WHEELS_UP_60S
        const bool ok1 = pressure_sensor_in_range(bse1->count, BSE_IMPLAUSIBILITY_MAX, BSE_IMPLAUSIBILITY_MIN);
        const bool ok2 = pressure_sensor_in_range(bse2->count, BSE_IMPLAUSIBILITY_MAX, BSE_IMPLAUSIBILITY_MIN);
        if(!ok1 && !ok2)
        {
            note_bad_sample(data, &plausibility_timer, entry);
            (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / BSE_FREQ));
            continue;
        }
        (void)ecu_elapsed_fault_timer_update(&plausibility_timer, false, entry,
                                             ECU_BSE_IMPLAUSIBILITY_LIMIT_MS);
        bse1->percent = pressure_sensor_get_percent(bse1);
        bse2->percent = pressure_sensor_get_percent(bse2);
        const float use1 = ok1 ? bse1->percent : bse2->percent;
        const float use2 = ok2 ? bse2->percent : bse1->percent;
        data->bse_warning = ecu_elapsed_fault_timer_update(
            &warning_timer, !ok1 || !ok2 || (fabsf(use1 - use2) > (float)PLAUSIBILITY_THRESH),
            entry, ECU_BSE_IMPLAUSIBILITY_LIMIT_MS);
        data->bse_fault = false;
        data->brake = (int)((use1 + use2) / 2.0f);
        data->rtd_brake_applied = fmaxf(use1, use2) >= ECU_RTD_BRAKE_MIN_PERCENT;
        set_brakelight(data->rtd_brake_applied || (data->brake >= BRAKE_LIGHT_THRESH));
#else
        const bool bse_range_ok = (pressure_sensor_in_range(bse1->count, BSE_IMPLAUSIBILITY_MAX, BSE_IMPLAUSIBILITY_MIN) &&
                        pressure_sensor_in_range(bse2->count, BSE_IMPLAUSIBILITY_MAX, BSE_IMPLAUSIBILITY_MIN));

        if(!bse_range_ok)
        {
            note_bad_sample(data, &plausibility_timer, entry);
            (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / BSE_FREQ));
            continue;
        }

        bse1->percent = pressure_sensor_get_percent(bse1);
        bse2->percent = pressure_sensor_get_percent(bse2);

        /* T.4.3.3 (2022): elapsed-time persistence, never loop count. */
        const bool bse_split =
            fabsf(bse1->percent - bse2->percent) >
            (float)PLAUSIBILITY_THRESH;
#if ECU_BSE_MISMATCH_WARN_ONLY
        data->bse_warning = ecu_elapsed_fault_timer_update(
            &warning_timer, bse_split, entry, ECU_BSE_IMPLAUSIBILITY_LIMIT_MS);
        (void)ecu_elapsed_fault_timer_update(&plausibility_timer, false, entry,
                                             ECU_BSE_IMPLAUSIBILITY_LIMIT_MS);
        data->bse_fault = false;
#else
        data->bse_fault = ecu_elapsed_fault_timer_update(
            &plausibility_timer, bse_split, entry, ECU_BSE_IMPLAUSIBILITY_LIMIT_MS);
#endif
        data->rtd_brake_applied = !bse_split &&
                                 bse1->percent >= ECU_RTD_BRAKE_MIN_PERCENT &&
                                 bse2->percent >= ECU_RTD_BRAKE_MIN_PERCENT;

        const float brake_raw = (bse1->percent + bse2->percent) / 2.0f;
        data->brake = (int)brake_raw;
        set_brakelight(data->bse_fault || (data->brake >= BRAKE_LIGHT_THRESH));

#endif

        (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / BSE_FREQ));
    }
}
