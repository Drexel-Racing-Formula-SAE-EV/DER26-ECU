/*
 * cooling_control.c
 * Flow, plausibility and pump command. Temperatures and pressure: drivers/sensors/sensor.c.
 * Author: Mahad Faisal* (2026)
 */
#include "logic/cooling/cooling_control.h"
#include "config/ecu_config.h"

#include <math.h>
#include <stddef.h>

#define ECU_BV2000_PULSES_PER_LITER     750.0f
#define ECU_BV2000_MIN_LPM              2.0f
#define ECU_BV2000_MAX_LPM              35.0f

static float clampf_local(float value, float low, float high)
{
    if(value < low) return low;
    if(value > high) return high;
    return value;
}

float ecu_coolant_flow_bv2000_from_hz(float frequency_hz, bool input_valid,
                                      bool *valid)
{
    if(valid != NULL) *valid = false;
    if(!input_valid || !isfinite(frequency_hz) || (frequency_hz < 0.0f))
    {
        return NAN;
    }
    const float flow_lpm = frequency_hz * 60.0f /
                           ECU_BV2000_PULSES_PER_LITER;
    if((flow_lpm < ECU_BV2000_MIN_LPM) ||
       (flow_lpm > ECU_BV2000_MAX_LPM))
    {
        return NAN;
    }
    if(valid != NULL) *valid = true;
    return flow_lpm;
}

void ecu_cooling_monitor_init(ecu_cooling_monitor_t *monitor)
{
    if(monitor == NULL) return;
    monitor->sample_count = 0u;
    monitor->bad_count = 0u;
    monitor->good_count = 0u;
    monitor->fault = false;
    monitor->fault_flags = 0u;
    monitor->ignored_reasons = 0u;
}

bool ecu_cooling_monitor_update(ecu_cooling_monitor_t *monitor,
                                const ecu_cooling_sample_t *sample)
{
    if((monitor == NULL) || (sample == NULL)) return true;
    if(monitor->sample_count != UINT16_MAX) monitor->sample_count++;

    uint16_t reasons = 0u;
    if(!sample->temp_in_valid) reasons |= ECU_COOLING_FAULT_TEMP_IN_SENSOR;
    if(!sample->temp_out_valid) reasons |= ECU_COOLING_FAULT_TEMP_OUT_SENSOR;
    if(!sample->pressure_valid) reasons |= ECU_COOLING_FAULT_PRESS_SENSOR;

    const bool past_startup = monitor->sample_count >=
                              ECU_COOLING_STARTUP_SAMPLES;
    const bool pump_expected = isfinite(sample->pump_command_pct) &&
                               (sample->pump_command_pct >= 20.0f);
    if(past_startup && pump_expected && !sample->flow_valid)
    {
        reasons |= ECU_COOLING_FAULT_FLOW_STALE;
    }
    if(sample->temp_in_valid && sample->temp_out_valid)
    {
        const float maximum_c = (sample->temp_in_c > sample->temp_out_c) ?
                                sample->temp_in_c : sample->temp_out_c;
        if(maximum_c >= ECU_COOLING_MAX_FLUID_C)
        {
            reasons |= ECU_COOLING_FAULT_OVER_TEMP;
        }
        if(fabsf(sample->temp_in_c - sample->temp_out_c) >=
           ECU_COOLING_MAX_TEMP_DELTA_C)
        {
            reasons |= ECU_COOLING_FAULT_TEMP_DELTA;
        }
    }
    if(past_startup && pump_expected && sample->flow_valid &&
       (sample->flow_lpm < ECU_COOLING_MIN_FLOW_LPM))
    {
        reasons |= ECU_COOLING_FAULT_LOW_FLOW;
    }
    if(sample->pressure_valid &&
       (sample->pressure_psi > ECU_COOLING_MAX_PRESSURE_PSI))
    {
        reasons |= ECU_COOLING_FAULT_OVER_PRESSURE;
    }

    /* Over-temperature clears only after the measured value is below the
     * explicit recovery threshold. This avoids chatter at 85 C. */
    if(monitor->fault && ((monitor->fault_flags & ECU_COOLING_FAULT_OVER_TEMP) != 0u) &&
       sample->temp_in_valid && sample->temp_out_valid &&
       ((sample->temp_in_c > ECU_COOLING_CLEAR_FLUID_C) ||
        (sample->temp_out_c > ECU_COOLING_CLEAR_FLUID_C)))
    {
        reasons |= ECU_COOLING_FAULT_OVER_TEMP;
    }

    reasons &= (uint16_t)~monitor->ignored_reasons;
    if(reasons != 0u)
    {
        monitor->good_count = 0u;
        if(monitor->bad_count < UINT8_MAX) monitor->bad_count++;
        monitor->fault_flags |= reasons;
        if(monitor->bad_count >= ECU_COOLING_TRIP_SAMPLES)
        {
            monitor->fault = true;
        }
    }
    else
    {
        monitor->bad_count = 0u;
        if(monitor->good_count < UINT8_MAX) monitor->good_count++;
        if(monitor->good_count >= ECU_COOLING_CLEAR_SAMPLES)
        {
            monitor->fault = false;
            monitor->fault_flags = 0u;
        }
    }
    return monitor->fault;
}

ecu_coolant_pump_command_t ecu_coolant_pump_command(float requested_pct,
                                                     bool failsafe_max,
                                                     bool manual)
{
    ecu_coolant_pump_command_t command = {0};
    command.requested_pct = requested_pct;
    if(failsafe_max || !isfinite(requested_pct))
    {
        /* PB8 drives an inverting low-side MOSFET. Gate low releases S, which
         * deliberately invokes the PCE-XL no-valid-PWM/full-speed fallback. */
        command.requested_pct = 100.0f;
        command.pump_s_duty_pct = 100.0f;
        command.mcu_gate_duty_pct = 0.0f;
        command.flags = ECU_COOLING_PUMP_FLAG_FAILSAFE_MAX;
    }
    else
    {
        requested_pct = clampf_local(requested_pct, 0.0f, 100.0f);
        command.requested_pct = requested_pct;
        command.pump_s_duty_pct = 12.0f + (0.81f * requested_pct);
        command.mcu_gate_duty_pct = 100.0f - command.pump_s_duty_pct;
        command.flags = ECU_COOLING_PUMP_FLAG_VALID_PWM;
    }
    if(manual) command.flags |= ECU_COOLING_PUMP_FLAG_MANUAL;
    return command;
}
