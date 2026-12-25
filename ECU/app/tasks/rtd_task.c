/**
* @file rtd_task.c
* @author Mahad Faisal* (current implementation, 2026)
* @note First version by Cole Bardin (cab572@drexel.edu)
* @brief
* @version 0.1
* @date 2023-09-28
*
* @copyright Copyright (c) 2023
*
*/

#include "app/tasks/rtd_task.h"
#include "main.h"
#include "config/ecu_config.h"
#include "logic/faults/ecu_safety.h"
#include "drivers/task_wait.h"

/**
* @brief Actual RTD task function
*
* @param arg App_data struct pointer converted to void pointer
*/
void rtd_task_fn(void *arg);

static StaticTask_t rtd_task_tcb;
static StackType_t rtd_task_stack[ECU_STACK_RTD_WORDS];
static TaskHandle_t rtd_task_handle = NULL;

TaskHandle_t rtd_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(rtd_task_handle == NULL)
    {
        rtd_task_handle = xTaskCreateStatic(rtd_task_fn,
            "RTD task", ECU_STACK_RTD_WORDS, (void *)data, RTD_PRIO | portPRIVILEGE_BIT,
            rtd_task_stack, &rtd_task_tcb);
    }
    return rtd_task_handle;
}

void rtd_task_fn(void *arg)
{
    app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }
    uint32_t entry;
    uint32_t buzz_start_tick = 0u;
    ecu_discrete_filter_t tsal_filter = {0};
    ecu_discrete_filter_t motor_ok_filter = {0};
    ecu_discrete_filter_t button_filter = {0};
    ecu_persistent_fault_t rtd_hold = {0};
#if ECU_TEST_RELAXED
    uint32_t start_ok_tick = 0u;
#endif

    ecu_discrete_filter_init(&tsal_filter);
    ecu_discrete_filter_init(&motor_ok_filter);
    ecu_discrete_filter_init(&button_filter);

    TickType_t last_cycle = xTaskGetTickCount();
    for(;;)
    {
        entry = osKernelGetTickCount();
        data->rtd_heartbeat_tick = entry;

        const bool button_raw = (HAL_GPIO_ReadPin(RTD_Go_GPIO_Port, RTD_Go_Pin) == GPIO_PIN_SET);
        const bool mtr_ok_raw = (HAL_GPIO_ReadPin(MTR_Ok_GPIO_Port, MTR_Ok_Pin) == GPIO_PIN_SET);
        /* data->tsal means "HV is on". The TSAL input pin (PC5) is not used. */
        /* CAN frames are stamped with HAL_GetTick(), which runs ahead of the
         * kernel tick. Read tick, age and voltage together so a frame arriving
         * in between cannot make the age wrap. */
        taskENTER_CRITICAL();
        const uint32_t hv_age_ms = cm200_frame_age_ms(&data->board.cm200, CM200_FRAME_VOLTAGE,
                                                      HAL_GetTick());
        const int16_t hv_bus_0p1v = data->board.cm200.dc_bus_voltage_0p1v;
        taskEXIT_CRITICAL();
        const bool tsal_decoded = ecu_hv_active(data->tsal, hv_bus_0p1v, hv_age_ms);
        const bool motor_ok_decoded = ECU_MTR_OK_ACTIVE_LOW ? !mtr_ok_raw : mtr_ok_raw;
        /* Three consecutive 50 Hz samples either way, so a glitch can neither
         * arm nor drop ready-to-drive. */
        data->tsal = !ecu_discrete_fault_update(&tsal_filter,
                                                 !tsal_decoded,
                                                 ECU_RTD_ASSERT_SAMPLES,
                                                 3u);
        const bool button_decoded = ECU_RTD_BUTTON_ACTIVE_LOW ? !button_raw : button_raw;
        /* Three samples in a row either way. Starts as pressed, so a button
         * held at power-up still has to be released first. */
        data->rtd_button = ecu_discrete_fault_update(&button_filter,
                                                     button_decoded, 3u, 3u);
        data->cascadia_ok = !ecu_discrete_fault_update(&motor_ok_filter,
                                                        !motor_ok_decoded,
                                                        ECU_RTD_ASSERT_SAMPLES,
                                                        3u);

        const ecu_fault_inputs_t faults = {
            .hard_fault = data->hard_fault,
            .apps_fault = data->apps_fault,
            .bse_fault = data->bse_fault,
            .bppc_fault = data->bppc_fault,
            /* A 0 A, missing or old power limit cuts torque but is not a fault:
             * it blocks arming and does not end ready-to-drive. */
            .ams_fault = (data->rtd_mode == RTD_ENABLED) ? data->ams_health_fault :
                                                           data->ams_fault,
            .canbus_fault = data->canbus_fault,
            .canbus_rx_fault = data->canbus_rx_fault,
            .canbus_tx_fault = data->canbus_tx_fault,
            .imd_fail = data->imd_fail,
            .bms_fail = data->bms_fail,
            .bspd_fail = data->bspd_fail,
            .cm200_fault = data->cm200_fault,
        };
        ecu_rtd_inputs_t inputs = {
            .tsal = data->tsal,
            .rtd_button = data->rtd_button,
            .cascadia_ok = data->cascadia_ok,
            .brake_applied = data->rtd_brake_applied,
            .faults = ecu_rtd_hold_faults(&rtd_hold, &faults,
                                          !data->cm200_ready,
                                          data->rtd_mode == RTD_ENABLED,
                                          entry),
        };

#if ECU_TEST_RELAXED
        /* A short fault does not start the sequence again. Torque needs every fault
         * gone in any case. IMD, BMS, BSPD and hard faults stop it at once. */
        ecu_fault_inputs_t now_faults = faults;
        now_faults.cm200_fault = data->cm200_fault_now || !data->cm200_ready;
        if((data->rtd_mode != RTD_BUZZING) ||
           (inputs.cascadia_ok && ecu_faults_clear(&now_faults)))
        {
            start_ok_tick = entry;
        }
        const bool start_finished = inputs.cascadia_ok && ecu_faults_clear(&inputs.faults);
        if((data->rtd_mode == RTD_BUZZING) &&
           ((uint32_t)(entry - start_ok_tick) < ECU_RTD_BUZZ_FAULT_MS) &&
           !faults.hard_fault && !faults.imd_fail && !faults.bms_fail && !faults.bspd_fail)
        {
            inputs.cascadia_ok = true;
            inputs.faults = (ecu_fault_inputs_t){0};
        }
#endif
        ecu_rtd_step_t step = ecu_rtd_step(data->rtd_mode, buzz_start_tick, &inputs, entry);
#if ECU_TEST_RELAXED
        if((data->rtd_mode == RTD_BUZZING) && (step.state == RTD_ENABLED) && !start_finished)
        {
            step.state = RTD_BUZZING;   /* wait until the last fault is cleared too */
        }
#endif
        data->rtd_mode = step.state;
        buzz_start_tick = step.buzz_start_tick;
        bool buzzer_on = step.buzzer_on;
        if(data->rtd_rearm_required)
        {
            /* CAN was restarted. Torque is already zero; the driver must
             * release and press the button again. HV stays on. */
            if((step.state == RTD_ENABLED) || (step.state == RTD_BUZZING))
            {
                data->rtd_mode = RTD_AWAIT_BUTTON_FALSE;
                buzzer_on = false;
            }
            data->rtd_rearm_required = false;
        }
        set_buzzer(buzzer_on);

        /* ECU_TEST_RELAXED: losing ready-to-drive cuts torque, HV stays on. */
        if(step.trip_pulse_requested && !ECU_TEST_RELAXED)
        {
            /* ERROR task is the sole owner of shutdown outputs. */
            data->rtd_trip_pulse_requested = true;
        }

        (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / RTD_FREQ));
    }
}
