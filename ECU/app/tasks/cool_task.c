/**
 * @file cool_task.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief DER26 coolant acquisition, plausibility and fail-safe pump control.
 */
#include "app/tasks/cool_task.h"
#include "app/values_table.h"
#include "main.h"
#include "config/ecu_config.h"
#include "drivers/sensors/sensor.h"
#include "logic/cooling/cooling_control.h"
#include "shared/diag/task_wait.h"

#include <math.h>

#define ADC3_MUTEX_TIMEOUT_MS 10u
#define COOLANT_FLOW_STALE_TIMEOUT_MS 1000u

void cool_task_fn(void *arg);

static StaticTask_t cool_task_tcb;
static StackType_t cool_task_stack[ECU_STACK_COOL_WORDS];
static TaskHandle_t cool_task_handle = NULL;

TaskHandle_t cool_task_start(app_data_t *data)
{
    if(data == NULL) return NULL;
    if(cool_task_handle == NULL)
    {
        cool_task_handle = xTaskCreateStatic(cool_task_fn,
            "COOL task", ECU_STACK_COOL_WORDS, (void *)data, COOL_PRIO | portPRIVILEGE_BIT,
            cool_task_stack, &cool_task_tcb);
    }
    return cool_task_handle;
}

#if ECU_COOLING_VALIDATED
static float cooling_auto_percent(const ecu_cooling_sample_t *sample,
                                  bool fault)
{
    if((sample == NULL) || fault || !sample->temp_in_valid ||
       !sample->temp_out_valid)
    {
        return NAN;
    }

    const float maximum_c = (sample->temp_in_c > sample->temp_out_c) ?
                            sample->temp_in_c : sample->temp_out_c;
    if(maximum_c <= 35.0f) return 25.0f;
    if(maximum_c >= 70.0f) return 100.0f;
    return 25.0f + ((maximum_c - 35.0f) * (75.0f / 35.0f));
}
#endif

void cool_task_fn(void *arg)
{
    app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

    flow_sensor_t *flow = &data->board.cool_flow;
    static sensor_reading_t coolant[SENSOR_COUNT];
    ADC_HandleTypeDef *const adc = data->board.stm32f767.hadc3;
    pwm_t *pump = &data->board.cool_pump;
    ecu_cooling_monitor_t monitor;
    ecu_cooling_monitor_init(&monitor);
    if(!ECU_COOLANT_TEMP_PRESSURE_SENSORS_INSTALLED)
        monitor.ignored_reasons |= ECU_COOLING_TEMP_PRESSURE_SENSOR_REASONS;
    if(!ECU_COOLANT_FLOW_SENSOR_REQUIRED)
        monitor.ignored_reasons |= ECU_COOLING_FLOW_SENSOR_REASONS;

    uint8_t adc_failures = 0u;
    TickType_t last_cycle = xTaskGetTickCount();
    for(;;)
    {
        const uint32_t entry = osKernelGetTickCount();
        data->cool_heartbeat_tick = entry;

        ecu_cooling_sample_t sample = {0};
        /* Not fitted: not read. The sample stays zero and invalid, so it never
         * drives over-temperature, temperature-delta or over-pressure. */
        if(ECU_COOLANT_TEMP_PRESSURE_SENSORS_INSTALLED)
        {
            bool adc_ok = false;
            if(lock_wait_acquire(&data->adc3_wait, data->board.stm32f767.adc3_mutex,
                                 ADC3_MUTEX_TIMEOUT_MS) == osOK)
            {
                adc_ok = true;
                for(sensor_id_t i = SENSOR_COOLANT_PRESSURE; i <= SENSOR_COOLANT_OUT; i++)
                {
                    sensor_read(i, adc, &coolant[i]);
                    adc_ok = adc_ok && (coolant[i].state != SENSOR_NO_READING);
                }
                osMutexRelease(data->board.stm32f767.adc3_mutex);
                sample.pressure_psi = coolant[SENSOR_COOLANT_PRESSURE].value;
                sample.temp_in_c = coolant[SENSOR_COOLANT_IN].value;
                sample.temp_out_c = coolant[SENSOR_COOLANT_OUT].value;
                sample.pressure_valid = coolant[SENSOR_COOLANT_PRESSURE].state == SENSOR_OK;
                sample.temp_in_valid = coolant[SENSOR_COOLANT_IN].state == SENSOR_OK;
                sample.temp_out_valid = coolant[SENSOR_COOLANT_OUT].state == SENSOR_OK;
            }
            adc_failures = adc_ok ? 0u : (uint8_t)(adc_failures + (adc_failures < UINT8_MAX));
            if(adc_failures >= 3u)
            {
                sample.pressure_valid = false;
                sample.temp_in_valid = false;
                sample.temp_out_valid = false;
            }
        }
        /* Bench only: hotter than it is, from a sensor that works. So it can cause a fault but
         * never hide one. */
        float held;
        if(der_held(&ecu_values, ECU_HOLD_COOLANT_IN, HAL_GetTick(), &held) && sample.temp_in_valid)
            sample.temp_in_c = fmaxf(sample.temp_in_c, held);
        if(der_held(&ecu_values, ECU_HOLD_COOLANT_OUT, HAL_GetTick(), &held) && sample.temp_out_valid)
            sample.temp_out_c = fmaxf(sample.temp_out_c, held);

        taskENTER_CRITICAL();
        /* Capture ISR stamps HAL_GetTick(); compare on the same clock. */
        flow_sensor_update_stale(flow, HAL_GetTick(), COOLANT_FLOW_STALE_TIMEOUT_MS);
        const float flow_frequency = flow->freq;
        const bool flow_input_valid = flow->valid && !flow->stale;
        taskEXIT_CRITICAL();
        sample.flow_lpm = ecu_coolant_flow_bv2000_from_hz(
            flow_frequency, flow_input_valid, &sample.flow_valid);

        uint8_t pump_mode;
        float manual_percent;
        taskENTER_CRITICAL();
        pump_mode = data->coolant_pump_mode;
        manual_percent = data->coolant_pump_manual_percent;
        taskEXIT_CRITICAL();

        bool manual = false;
        bool failsafe_max = false;
        float requested_pct = 100.0f;
        if(pump_mode == 1u)
        {
            failsafe_max = true;
        }
        else if(pump_mode == 2u)
        {
            manual = true;
            requested_pct = manual_percent;
        }
        else
        {
            /* Until assembled-loop validation closes ECU_COOLING_VALIDATED,
             * AUTO intentionally uses the pump's full-speed fail-safe. */
#if ECU_COOLING_VALIDATED
            requested_pct = cooling_auto_percent(&sample, monitor.fault);
            failsafe_max = !isfinite(requested_pct);
#else
            failsafe_max = true;
#endif
        }

        if(!ECU_COOLANT_TEMP_PRESSURE_SENSORS_INSTALLED)
        {
            /* No temperature/pressure feedback: pump always at full speed,
             * whatever mode was requested. */
            failsafe_max = true;
            manual = false;
            requested_pct = 100.0f;
        }
        if(!monitor.fault && der_held(&ecu_values, ECU_HOLD_PUMP, HAL_GetTick(), &held))
        {
            failsafe_max = false;
            manual = true;
            requested_pct = held;
        }
        ecu_coolant_pump_command_t pump_command =
            ecu_coolant_pump_command(requested_pct, failsafe_max, manual);
        if(pwm_set_percent(pump, pump_command.mcu_gate_duty_pct) != 0)
        {
            pump_command = ecu_coolant_pump_command(NAN, true, manual);
            (void)pwm_set_percent(pump, 0.0f);
        }
        sample.pump_command_pct = pump_command.requested_pct;

        const bool cooling_fault =
            ecu_cooling_monitor_update(&monitor, &sample);
        const bool telemetry_valid = sample.temp_in_valid &&
                                     sample.temp_out_valid &&
                                     sample.pressure_valid &&
                                     sample.flow_valid;

        taskENTER_CRITICAL();
        data->coolant_pressure = sample.pressure_psi;
        data->coolant_temp_in = sample.temp_in_c;
        data->coolant_temp_out = sample.temp_out_c;
        data->coolant_flow = sample.flow_lpm;
        data->coolant_telemetry_valid = telemetry_valid;
        data->coolant_fault = cooling_fault;
        data->coolant_fault_flags = monitor.fault_flags;
        data->coolant_pump_command_percent = pump_command.requested_pct;
        data->coolant_pump_s_duty_percent = pump_command.pump_s_duty_pct;
        data->coolant_pump_gate_duty_percent = pump_command.mcu_gate_duty_pct;
        data->coolant_pump_flags = pump_command.flags;
        taskEXIT_CRITICAL();

        (void)task_wait_next(&last_cycle, pdMS_TO_TICKS(1000u / COOL_FREQ));
    }
}
