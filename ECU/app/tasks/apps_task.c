/**
 * @file apps_task.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief APPS acquisition and 100 Hz torque-candidate generation.
 *
 * The APPS task performs the bounded model/search work and publishes a
 * torque-command contract.  It does not claim that the command was applied.
 * The CAN task performs the final comparison-only re-verification after any
 * mailbox delay and updates clamp state only after the CM200 packet is
 * accepted into a hardware transmit mailbox.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "logic/pedals/ecu_pedal_curve.h"
#include "drivers/chip_supply.h"
#include "logic/pedals/ecu_pedal_event.h"
#include "main.h"
#include "app/tasks/apps_task.h"
#include "drivers/canbus.h"
#include "drivers/cm200.h"
#include "drivers/task_wait.h"
#include "logic/faults/ecu_safety.h"
#include "logic/faults/elapsed_fault_timer.h"
#include "logic/torque/ecu_pack_current_calibration.h"
#include "logic/torque/ecu_torque_clamp.h"

void apps_task_fn(void *arg);

static StaticTask_t apps_task_tcb;
static StackType_t apps_task_stack[ECU_STACK_APPS_WORDS];
static TaskHandle_t apps_task_handle = NULL;

static uint32_t age_ms_to_us(uint32_t age_ms)
{
    return (age_ms > (UINT32_MAX / 1000u)) ? UINT32_MAX : (age_ms * 1000u);
}

static int16_t torque_nm_to_0p1nm(float torque_nm)
{
    const float scaled = torque_nm * 10.0f;
    if(scaled >= 32767.0f)
    {
        return INT16_MAX;
    }
    if(scaled <= -32768.0f)
    {
        return INT16_MIN;
    }
    /* Clamp output is already quantized toward zero. Round only to recover
     * the intended integer from binary floating-point representation. */
    return (int16_t)lrintf(scaled);
}

TaskHandle_t apps_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(apps_task_handle == NULL)
    {
        apps_task_handle = xTaskCreateStatic(apps_task_fn,
            "APPS task", ECU_STACK_APPS_WORDS, (void *)data, APPS_PRIO | portPRIVILEGE_BIT,
            apps_task_stack, &apps_task_tcb);
    }
    return apps_task_handle;
}

static bool torque_allowed_now(const app_data_t *data)
{
    const ecu_torque_inputs_t torque_inputs = {
        .cascadia_ok = data->cascadia_ok,
        .hard_fault = data->hard_fault || data->current_model_residual_fault,
        .apps_fault = data->apps_fault,
        .bppc_fault = data->bppc_fault,
        .bse_fault = data->bse_fault,
        .ams_fault = data->ams_fault,
        .canbus_fault = (data->canbus_fault || data->canbus_hw_fault),
        .canbus_rx_fault = data->canbus_rx_fault,
        .canbus_tx_fault = data->canbus_tx_fault,
        .imd_fail = data->imd_fail,
        .bms_fail = data->bms_fail,
        .bspd_fail = data->bspd_fail,
        .cm200_fault = (data->cm200_fault || !data->cm200_ready),
        .rtd_mode = data->rtd_mode,
    };
    return ecu_torque_allowed(&torque_inputs);
}

static int pedal_percent(const poten_t *apps1, const poten_t *apps2)
{
    /* Sensors that disagree: use the one that asks for less until the 90 ms are
     * over, so a wire that breaks high cannot start the motor. */
    const bool split = ECU_APPS_MISMATCH_WARN_ONLY ||
        (fabsf(apps1->percent - apps2->percent) > (float)PLAUSIBILITY_THRESH);
    const float percent = 100.0f -
        (split ? fmaxf(apps1->percent, apps2->percent) : ((apps1->percent + apps2->percent) / 2.0f));
    const float dead = (float)ECU_PEDAL_DEADBAND_PERCENT;
    const float scaled = (percent - dead) * 100.0f / (100.0f - dead);
    return (scaled < 0.0f) ? 0 : (int)scaled;
}

/* Sleep until the next full cycle. In fast mode, sample the pedal every
 * ECU_PEDAL_SAMPLE_MS meanwhile and return early when it moved or torque must be
 * removed. Fault decisions stay in the full cycle: extra samples neither trip
 * nor hide one, and an out-of-range sample is simply left out of the average. */
static bool wait_for_cycle(app_data_t *data, uint32_t entry, const ecu_pedal_event_t *last)
{
    /* The torque command is out, and this task owns ADC1. */
    static uint8_t supply_cycle;
    if((++supply_cycle % (APPS_FREQ / 10u)) == 0u) chip_supply_sample();
#if ECU_PEDAL_EVENTS
    poten_t *const apps1 = &data->board.apps1;
    poten_t *const apps2 = &data->board.apps2;
    for(uint32_t t = ECU_PEDAL_SAMPLE_MS; t < (1000u / APPS_FREQ); t += ECU_PEDAL_SAMPLE_MS)
    {
        osDelayUntil(entry + t);
        const bool ok =
            (stm32f767_adc_read_checked(apps1->handle, &apps1->count) == HAL_OK) &&
            (stm32f767_adc_read_checked(apps2->handle, &apps2->count) == HAL_OK) &&
            poten_check_failure(apps1->count, APPS1_FAULT_MAX, APPS1_FAULT_MIN) &&
            poten_check_failure(apps2->count, APPS2_FAULT_MAX, APPS2_FAULT_MIN);
        if(ok)
        {
            apps1->percent = poten_get_percent(apps1);
            apps2->percent = poten_get_percent(apps2);
        }
        if(ecu_pedal_event(last, pedal_percent(apps1, apps2), torque_allowed_now(data),
                           osKernelGetTickCount() - entry))
        {
            return true;
        }
    }
#else
    (void)data;
    (void)last;
#endif
    osDelayUntil(entry + (1000u / APPS_FREQ));
    return false;
}

void apps_task_fn(void *arg)
{
    app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

    poten_t *apps1 = &data->board.apps1;
    poten_t *apps2 = &data->board.apps2;
    int16_t slew_torque_0p1nm = 0;
    uint8_t disable_unlock_cycles = ECU_CM200_DISABLE_UNLOCK_CYCLES;
    ecu_elapsed_fault_timer_t plausibility_timer = {0};
#if ECU_APPS_MISMATCH_WARN_ONLY
    ecu_elapsed_fault_timer_t warning_timer = {0};
#endif
    ecu_pedal_event_t last_cycle = {0};
    uint32_t last_entry = osKernelGetTickCount() - (1000u / APPS_FREQ);
    uint32_t cut_since = last_entry;
    bool pedal_release_needed = true;
    uint32_t cm200_restarts = data->board.cm200.restart_count;
#if ECU_TEST_RELAXED
    uint32_t ready_tick = last_entry;
    bool inverter_ran = false;  /* since the pedal was pressed */
#endif

    TickType_t counted = xTaskGetTickCount();
    for(;;)
    {
        task_wait_count(&counted, pdMS_TO_TICKS(1000u / APPS_FREQ));
        const uint32_t entry = osKernelGetTickCount();
        data->apps_heartbeat_tick = entry;
        const uint32_t cycle_ms = entry - last_entry;
        last_entry = entry;
        last_cycle.torque_active = false;

        const bool adc_ok =
            (stm32f767_adc_read_checked(apps1->handle, &apps1->count) == HAL_OK) &&
            (stm32f767_adc_read_checked(apps2->handle, &apps2->count) == HAL_OK);

        const bool apps_range_ok = adc_ok &&
            poten_check_failure(apps1->count,
                                APPS1_FAULT_MAX,
                                APPS1_FAULT_MIN) &&
            poten_check_failure(apps2->count,
                                APPS2_FAULT_MAX,
                                APPS2_FAULT_MIN);
        bool apps_split = false;
        if(apps_range_ok)
        {
            /* T.4.2.5 (2022). Plausibility uses the current samples so the moving
             * average cannot conceal a sensor split for the permitted interval. */
            apps_split = fabsf(poten_get_raw_percent(apps1) - poten_get_raw_percent(apps2)) >
                (float)PLAUSIBILITY_THRESH;
            apps1->percent = poten_get_percent(apps1);
            apps2->percent = poten_get_percent(apps2);
            data->throttle = pedal_percent(apps1, apps2);
        }
        /* The averages catch up a few samples after a split ends. */
#if ECU_APPS_MISMATCH_WARN_ONLY
        data->pedal_unproven = !apps_range_ok;
        data->apps_warning = ecu_elapsed_fault_timer_update(
            &warning_timer, apps_split, entry, ECU_APPS_IMPLAUSIBILITY_LIMIT_MS);
        apps_split = false;
#else
        data->pedal_unproven = !apps_range_ok || apps_split ||
            (fabsf(apps1->percent - apps2->percent) > (float)PLAUSIBILITY_THRESH);
#endif
        /* Unreadable, out of range or split: 90 ms, then a fault that cuts
         * torque. A bad sample never moves the throttle; the last good value
         * stands until then. */
        data->apps_fault = ecu_elapsed_fault_timer_update(
            &plausibility_timer, !apps_range_ok || apps_split, entry,
            ECU_APPS_IMPLAUSIBILITY_LIMIT_MS);

        /* Diagnostics only: record the sweep range for characterization. */
        if(adc_ok)
        {
            if(data->apps_sweep_reset_requested || !data->apps_sweep_valid)
            {
                data->apps1_count_min = data->apps1_count_max = apps1->count;
                data->apps2_count_min = data->apps2_count_max = apps2->count;
                data->apps_sweep_reset_requested = false;
                data->apps_sweep_valid = true;
            }
            if(apps1->count < data->apps1_count_min) data->apps1_count_min = apps1->count;
            if(apps1->count > data->apps1_count_max) data->apps1_count_max = apps1->count;
            if(apps2->count < data->apps2_count_min) data->apps2_count_min = apps2->count;
            if(apps2->count > data->apps2_count_max) data->apps2_count_max = apps2->count;
        }

        /* See ECU_PEDAL_RELEASE_AFTER_MS. */
#if ECU_TEST_RELAXED
        if(data->cm200_ready) ready_tick = entry;
#endif
        const bool torque_ok = torque_allowed_now(data);
        if((data->throttle < BPPC_APPS_L_THRESH) && !data->pedal_unproven)
        {
            pedal_release_needed = false;
            cut_since = entry;
        }
#if ECU_TEST_RELAXED
        /* An inverter that was lost, faulted or restarted: lift the pedal first. */
        else if((uint32_t)(entry - ready_tick) >= ECU_CM200_LOST_MS)
        {
            pedal_release_needed = true;
        }
        /* Asked for torque, but the inverter stopped giving it. */
        else if(torque_ok && (data->cm200_command_torque_0p1nm != 0) &&
                (!inverter_ran || (data->board.cm200.commanded_torque_0p1nm != 0)))
#else
        else if(torque_ok && (data->cm200_command_torque_0p1nm != 0))
#endif
        {
            cut_since = entry;
        }
        else if((uint32_t)(entry - cut_since) >= ECU_PEDAL_RELEASE_AFTER_MS)
        {
            pedal_release_needed = true;
        }
#if ECU_TEST_RELAXED
        inverter_ran = (data->throttle >= BPPC_APPS_L_THRESH) &&
            (inverter_ran || (data->board.cm200.commanded_torque_0p1nm != 0));
#endif
        /* The CM200 restarted: no torque until the pedal has been released. */
        if(data->board.cm200.restart_count != cm200_restarts)
        {
            cm200_restarts = data->board.cm200.restart_count;
            pedal_release_needed = (data->throttle >= BPPC_APPS_L_THRESH) || data->pedal_unproven;
        }
        const bool torque_allowed = torque_ok && !pedal_release_needed;
        data->lift_pedal = torque_ok && pedal_release_needed;
        canbus_tx_request_t tx_request;
        memset(&tx_request, 0, sizeof(tx_request));
        tx_request.packet.id = CM_CANBUS_ID;
        ecu_cm200_build_disable_packet(tx_request.packet.data);

        if(!ECU_OUTPUTS_INHIBITED &&
           ecu_cm200_update_unlock(torque_allowed, &disable_unlock_cycles))
        {
            last_cycle.torque_active = true;
            const int16_t target_torque_0p1nm =
                ecu_pedal_torque_request(data->throttle, PEDAL_FULL_TORQUE_0P1NM,
                                         ECU_PEDAL_SQUARED != 0);

            der26_power_immediate_authority_t authority;
            ecu_torque_clamp_state_t state_snapshot;
            int16_t speed_rpm;
            int16_t vdc_0p1v;
            int16_t inv_temp_0p1c;
            int16_t motor_temp_0p1c;
            int16_t torque_feedback_0p1nm;
            int16_t positive_cap_0p1nm;
            int16_t negative_cap_0p1nm;
            uint32_t speed_generation;
            uint32_t vdc_generation;
            uint32_t temperature_generation;
            uint32_t capability_generation;
            uint32_t speed_age_ms;
            uint32_t vdc_age_ms;
            uint32_t temperature_age_ms;
            bool authority_valid;
            bool inverter_enabled;
            bool cm200_ready;
            bool internal_state_fresh;
            bool torque_feedback_fresh;

            taskENTER_CRITICAL();
            const uint32_t snapshot_ms = HAL_GetTick();
            int16_t capability_limited_0p1nm =
                cm200_clamp_motoring_torque(&data->board.cm200,
                                            target_torque_0p1nm);
#if ECU_PACK_60S
            if(capability_limited_0p1nm > ECU_WHEELS_UP_MOTORING_CEILING_0P1NM)
            {
                capability_limited_0p1nm = ECU_WHEELS_UP_MOTORING_CEILING_0P1NM;
            }
#endif
            authority = data->board.ams.power_authority;
            authority_valid = data->board.ams.power_authority_valid;
            speed_rpm = data->board.cm200.motor_speed_rpm;
            vdc_0p1v = data->board.cm200.dc_bus_voltage_0p1v;
            inv_temp_0p1c = data->board.cm200.inverter_hotspot_temp_0p1c;
            motor_temp_0p1c = data->board.cm200.motor_temp_0p1c;
            torque_feedback_0p1nm = data->board.cm200.torque_feedback_0p1nm;
            positive_cap_0p1nm =
                data->board.cm200.motor_torque_available_0p1nm;
            negative_cap_0p1nm =
                data->board.cm200.regen_torque_available_0p1nm;
            speed_generation =
                data->board.cm200.frame[CM200_FRAME_MOTOR_POSITION].content_generation;
            vdc_generation =
                data->board.cm200.frame[CM200_FRAME_VOLTAGE].content_generation;
            temperature_generation =
                data->board.cm200.frame[CM200_FRAME_TEMPERATURES_3].content_generation;
            capability_generation =
                data->board.cm200.frame[CM200_FRAME_TORQUE_CAPABILITY].content_generation;
            speed_age_ms = cm200_frame_age_ms(&data->board.cm200,
                                               CM200_FRAME_MOTOR_POSITION,
                                               snapshot_ms);
            vdc_age_ms = cm200_frame_age_ms(&data->board.cm200,
                                             CM200_FRAME_VOLTAGE,
                                             snapshot_ms);
            temperature_age_ms = cm200_frame_age_ms(
                &data->board.cm200, CM200_FRAME_TEMPERATURES_3, snapshot_ms);
            inverter_enabled = data->board.cm200.inverter_enabled;
            cm200_ready = data->cm200_ready;
            internal_state_fresh =
                data->board.cm200.frame[CM200_FRAME_INTERNAL_STATES].valid &&
                data->board.cm200.frame[CM200_FRAME_INTERNAL_STATES].sane &&
                !data->board.cm200.frame[CM200_FRAME_INTERNAL_STATES].stale;
            torque_feedback_fresh =
                data->board.cm200.frame[CM200_FRAME_TORQUE_TIMER].valid &&
                data->board.cm200.frame[CM200_FRAME_TORQUE_TIMER].sane &&
                !data->board.cm200.frame[CM200_FRAME_TORQUE_TIMER].stale;
            state_snapshot = data->torque_clamp_state;
#if ECU_MEASURED_CURRENT_LIMITER
            const ecu_char_limiter_t char_limiter_snapshot = data->char_limiter;
            const bool char_current_fresh =
                ams_slow_current_fresh(&data->board.ams, snapshot_ms,
                                       ECU_CHAR_MAX_MEASUREMENT_AGE_MS) ||
                ams_fast_current_fresh(&data->board.ams, snapshot_ms,
                                       ECU_CHAR_MAX_FAST_AGE_MS);
#endif
            taskEXIT_CRITICAL();

            data->cm200_target_torque_0p1nm = capability_limited_0p1nm;

            /* Comfort slew is applied before the safety clamp. Any clamp
             * reduction or zero can bypass the comfort trajectory later. */
            slew_torque_0p1nm = ecu_torque_slew_limit(
                slew_torque_0p1nm,
                capability_limited_0p1nm,
                ecu_pedal_slew_step(ECU_TORQUE_RISE_STEP_0P1NM, cycle_ms),
                ecu_pedal_slew_step(ECU_TORQUE_FALL_STEP_0P1NM, cycle_ms));

            const float zero_confirm_nm =
                g_ecu_pack_current_calibration.zero_enter_nm;
            const bool physical_zero_confirmed =
                (internal_state_fresh && !inverter_enabled) ||
                (torque_feedback_fresh &&
                 (abs(torque_feedback_0p1nm) <=
                  (int16_t)(zero_confirm_nm * 10.0f)));

            const ecu_torque_clamp_input_t clamp_input = {
                .requested_torque_nm = (float)slew_torque_0p1nm * 0.1f,
                .motor_speed_rpm = (float)speed_rpm,
                .dc_bus_voltage_v = (float)vdc_0p1v * 0.1f,
                .inverter_temp_c = (float)inv_temp_0p1c * 0.1f,
                .motor_temp_c = (float)motor_temp_0p1c * 0.1f,
                .cm200_positive_cap_nm = (float)positive_cap_0p1nm * 0.1f,
                .cm200_negative_cap_nm = (float)negative_cap_0p1nm * 0.1f,
                .dcl_a = authority.discharge.current_limit_a,
                .ccl_a = authority.charge_regen.current_limit_a,
                .now_us = snapshot_ms * 1000u,
                .motor_speed_age_us = age_ms_to_us(speed_age_ms),
                .dc_bus_voltage_age_us = age_ms_to_us(vdc_age_ms),
                .inverter_temp_age_us = age_ms_to_us(temperature_age_ms),
                .motor_temp_age_us = age_ms_to_us(temperature_age_ms),
                .speed_generation = speed_generation,
                .vdc_generation = vdc_generation,
                .temperature_generation = temperature_generation,
                .capability_generation = capability_generation,
                .authority_received_ms = authority.received_ms,
                .calibration_generation =
                    data->pack_current_calibration_runtime.generation,
                .authority_counter = authority.counter,
                .discharge_authorized =
                    authority.discharge.authorized != 0u,
                .charge_authorized =
                    authority.charge_regen.authorized != 0u,
                .authority_valid = authority_valid,
                .operating_point_valid = cm200_ready && (vdc_0p1v > 0),
                .physical_zero_confirmed = physical_zero_confirmed,
            };

            ecu_torque_clamp_output_t clamp_output;
            const bool dwt_available = stm32f767_cycle_counter_available();
            const uint32_t clamp_start_cycles =
                stm32f767_cycle_counter_read();
#if ECU_MEASURED_CURRENT_LIMITER
            /* Characterization: no model clamp. Measured-current limiter,
             * motoring only, fixed ceiling. Re-checked at the CAN commit. */
            (void)state_snapshot;
            memset(&clamp_output, 0, sizeof(clamp_output));
            clamp_output.selected_torque_nm = ecu_char_select_torque(
                &char_limiter_snapshot,
                clamp_input.requested_torque_nm,
                (float)ECU_WHEELS_UP_MOTORING_CEILING_0P1NM * 0.1f,
                clamp_input.cm200_positive_cap_nm,
                clamp_input.authority_valid,
                clamp_input.discharge_authorized,
                clamp_input.dcl_a,
                char_current_fresh);
            clamp_output.selected_nonzero =
                clamp_output.selected_torque_nm != 0.0f;
            clamp_output.reason =
                (clamp_input.requested_torque_nm <= 0.0f) ?
                    ECU_CLAMP_REASON_ZERO_REQUEST :
                (!clamp_input.authority_valid ||
                 !clamp_input.discharge_authorized) ?
                    ECU_CLAMP_REASON_AUTHORITY_INVALID :
                (clamp_output.selected_torque_nm <
                 clamp_input.requested_torque_nm) ?
                    ECU_CLAMP_REASON_CURRENT_LIMIT :
                    ECU_CLAMP_REASON_NONE;
            clamp_output.computation_timestamp_us = clamp_input.now_us;
            clamp_output.speed_generation = speed_generation;
            clamp_output.vdc_generation = vdc_generation;
            clamp_output.temperature_generation = temperature_generation;
            clamp_output.capability_generation = capability_generation;
            clamp_output.calibration_generation =
                clamp_input.calibration_generation;
            clamp_output.output_valid = true;
            const bool clamp_ok = true;
#else
            const bool clamp_ok = ecu_torque_clamp_run(
                &clamp_input,
                &data->pack_current_calibration_runtime,
                &state_snapshot,
                &clamp_output);
#endif
            const uint32_t clamp_elapsed_cycles = dwt_available ?
                (uint32_t)(stm32f767_cycle_counter_read() -
                           clamp_start_cycles) : 0u;
            const uint32_t clamp_elapsed_us =
                stm32f767_cycles_to_us(clamp_elapsed_cycles);
            const uint32_t clamp_done = osKernelGetTickCount();
            const bool clamp_tick_overrun =
                ((uint32_t)(clamp_done - entry) >=
                 (ECU_CLAMP_CONTROL_PERIOD_US / 1000u));
            const bool clamp_deadline_overrun =
                clamp_tick_overrun ||
                (dwt_available &&
                 (clamp_elapsed_us >= ECU_TORQUE_CLAMP_HARD_BUDGET_US));

            data->torque_clamp_last_cycles = clamp_elapsed_cycles;
            if(clamp_elapsed_cycles > data->torque_clamp_max_cycles)
            {
                data->torque_clamp_max_cycles = clamp_elapsed_cycles;
            }
            if(dwt_available &&
               (clamp_elapsed_us >= ECU_TORQUE_CLAMP_SOFT_BUDGET_US))
            {
                if(data->torque_clamp_soft_overrun_count != UINT32_MAX)
                {
                    data->torque_clamp_soft_overrun_count++;
                }
            }
            if(clamp_deadline_overrun)
            {
                if(data->torque_clamp_deadline_overrun_count != UINT32_MAX)
                {
                    data->torque_clamp_deadline_overrun_count++;
                }
                if(data->torque_clamp_consecutive_overruns != UINT32_MAX)
                {
                    data->torque_clamp_consecutive_overruns++;
                }

                /* A hard timing miss cannot commit nonzero torque. Two
                 * consecutive misses latch a supervisor-visible safety fault
                 * and deassert Firmware_OK through the error task. */
                if(clamp_ok && clamp_output.output_valid)
                {
                    ecu_torque_clamp_force_static_zero(
                        &clamp_input,
                        &data->pack_current_calibration_runtime,
                        &state_snapshot,
                        ECU_CLAMP_REASON_DEADLINE_OVERRUN,
                        &clamp_output);
                }
                if(data->torque_clamp_consecutive_overruns >=
                   ECU_TORQUE_CLAMP_OVERRUN_TRIP_COUNT)
                {
                    data->torque_clamp_overrun_fault = true;
                }
            }
            else
            {
                data->torque_clamp_consecutive_overruns = 0u;
            }

            data->torque_clamp_steady_calls = clamp_output.steady_model_calls;
            data->torque_clamp_transition_calls =
                clamp_output.transition_model_calls;
            data->torque_clamp_cells_evaluated =
                clamp_output.torque_cells_evaluated;
            data->torque_clamp_output_valid =
                clamp_ok && clamp_output.output_valid;
            data->battery_authority_state =
                (uint8_t)clamp_output.battery_authority_state;

            if(clamp_ok && clamp_output.output_valid)
            {
                tx_request.torque_contract.candidate = clamp_output;
                tx_request.torque_contract.input_snapshot = clamp_input;
                tx_request.torque_contract.valid = true;
                tx_request.torque_contract_valid = true;

                const int16_t selected_0p1nm =
                    torque_nm_to_0p1nm(clamp_output.selected_torque_nm);
                if(selected_0p1nm == 0)
                {
                    /* Safety zero does not wait for comfort-slew decay. */
                    slew_torque_0p1nm = 0;
                    ecu_cm200_build_disable_packet(tx_request.packet.data);
                }
                else
                {
                    ecu_cm200_build_torque_packet(tx_request.packet.data,
                                                  selected_0p1nm);
                }
            }
            else
            {
                slew_torque_0p1nm = 0;
                data->torque_clamp_reason =
                    (uint8_t)ECU_CLAMP_REASON_CALIBRATION_INVALID;
                ecu_cm200_build_disable_packet(tx_request.packet.data);
            }
        }
        else
        {
            /* Fault and inhibit transitions bypass normal comfort slew. */
            slew_torque_0p1nm = 0;
            data->cm200_target_torque_0p1nm = 0;
            data->torque_clamp_output_valid = false;
            if(data->current_model_residual_fault)
            {
                data->torque_clamp_reason =
                    (uint8_t)ECU_CLAMP_REASON_CURRENT_MODEL_RESIDUAL;
            }
            ecu_cm200_build_disable_packet(tx_request.packet.data);
        }

        /* Latest-value mailbox: a newer disable replaces any older unsent
         * positive torque. Actual committed state is updated by CAN task only. */
        if(canbus_queue_tx(&data->board.canbus, &tx_request) != HAL_OK)
        {
            data->canbus_tx_fault = true;
        }

        last_cycle.commanded_percent = data->throttle;
        last_cycle.was_event = wait_for_cycle(data, entry, &last_cycle);
    }
}
