/**
 * @file apps_task.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief APPS acquisition and 100 Hz torque-candidate generation.
 *
 * The APPS task reads the pedal, runs the torque chain (logic/torque/torque_chain.h)
 * and publishes a torque-command contract.  It does not claim that the command was applied.
 * The CAN task performs the final comparison-only re-verification after any
 * mailbox delay and updates clamp state only after the CM200 packet is
 * accepted into a hardware transmit mailbox.
 */

#include <math.h>
#include <string.h>

#include "shared/diag/chip_supply.h"
#include "logic/pedals/ecu_pedal_event.h"
#include "main.h"
#include "app/tasks/apps_task.h"
#include "app/fault_flags.h"
#include "drivers/canbus.h"
#include "drivers/cm200.h"
#include "shared/diag/task_wait.h"
#include "logic/faults/ecu_safety.h"
#include "logic/faults/elapsed_fault_timer.h"
#include "logic/torque/ecu_pack_current_calibration.h"
#include "logic/torque/torque_chain.h"

void apps_task_fn(void *arg);

static StaticTask_t apps_task_tcb;
static StackType_t apps_task_stack[ECU_STACK_APPS_WORDS];
static TaskHandle_t apps_task_handle = NULL;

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
    return ecu_torque_allowed(ecu_fault_flags(data, ECU_FAULTS_CUT_TORQUE),
                              data->cascadia_ok, data->rtd_mode);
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

static inline bool frame_fresh(const cm200_frame_health_t *frame)
{
    return frame->valid && frame->sane && !frame->stale;
}

/* Everything the torque chain looks at, as it is at one moment. */
static void take_snapshot(app_data_t *data, torque_in_t *in)
{
    const cm200_t *cm200 = &data->board.cm200;
    const cm200_frame_health_t *frame = cm200->frame;
    in->calibration = &data->pack_current_calibration_runtime;
    in->zero_torque_nm = g_ecu_pack_current_calibration.zero_enter_nm;

    taskENTER_CRITICAL();
    in->now_ms = HAL_GetTick();
    in->speed_rpm = cm200->motor_speed_rpm;
    in->dc_bus_0p1v = cm200->dc_bus_voltage_0p1v;
    in->inverter_temp_0p1c = cm200->inverter_hotspot_temp_0p1c;
    in->motor_temp_0p1c = cm200->motor_temp_0p1c;
    in->torque_feedback_0p1nm = cm200->torque_feedback_0p1nm;
    in->available_0p1nm = cm200->motor_torque_available_0p1nm;
    in->regen_available_0p1nm = cm200->regen_torque_available_0p1nm;
    in->available_fresh = frame_fresh(&frame[CM200_FRAME_TORQUE_CAPABILITY]);
    in->torque_feedback_fresh = frame_fresh(&frame[CM200_FRAME_TORQUE_TIMER]);
    in->state_fresh = frame_fresh(&frame[CM200_FRAME_INTERNAL_STATES]);
    in->inverter_enabled = cm200->inverter_enabled;
    in->inverter_ready = data->cm200_ready;
    in->speed_age_ms = cm200_frame_age_ms(cm200, CM200_FRAME_MOTOR_POSITION, in->now_ms);
    in->dc_bus_age_ms = cm200_frame_age_ms(cm200, CM200_FRAME_VOLTAGE, in->now_ms);
    in->temperature_age_ms = cm200_frame_age_ms(cm200, CM200_FRAME_TEMPERATURES_3, in->now_ms);
    in->speed_generation = frame[CM200_FRAME_MOTOR_POSITION].content_generation;
    in->dc_bus_generation = frame[CM200_FRAME_VOLTAGE].content_generation;
    in->temperature_generation = frame[CM200_FRAME_TEMPERATURES_3].content_generation;
    in->available_generation = frame[CM200_FRAME_TORQUE_CAPABILITY].content_generation;

    const der26_power_immediate_authority_t *limit = &data->board.ams.power_authority;
    in->discharge_limit_a = limit->discharge.current_limit_a;
    in->charge_limit_a = limit->charge_regen.current_limit_a;
    in->ams_limit_received_ms = limit->received_ms;
    in->ams_limit_counter = limit->counter;
    in->discharge_authorized = limit->discharge.authorized != 0u;
    in->charge_authorized = limit->charge_regen.authorized != 0u;
    in->ams_limit_valid = data->board.ams.power_authority_valid;

    in->clamp_state = data->torque_clamp_state;
#if ECU_MEASURED_CURRENT_LIMITER
    in->limiter = data->char_limiter;
    in->current_fresh =
        ams_slow_current_fresh(&data->board.ams, in->now_ms, ECU_CHAR_MAX_MEASUREMENT_AGE_MS) ||
        ams_fast_current_fresh(&data->board.ams, in->now_ms, ECU_CHAR_MAX_FAST_AGE_MS);
#endif
    taskEXIT_CRITICAL();
}

static void count(volatile uint32_t *counter)
{
    if(*counter != UINT32_MAX)
    {
        (*counter)++;
    }
}

/* Returns true when the run took too long for its torque to be used. Bookkeeping, so it stays
 * in flash: the 16 KB of fast memory are full. */
static __attribute__((noinline)) bool note_chain_time(app_data_t *data, uint32_t cycles, bool dwt_available, uint32_t entry)
{
    const uint32_t us = stm32f767_cycles_to_us(cycles);
    const bool late =
        ((uint32_t)(osKernelGetTickCount() - entry) >= (ECU_CLAMP_CONTROL_PERIOD_US / 1000u)) ||
        (dwt_available && (us >= ECU_TORQUE_CLAMP_HARD_BUDGET_US));

    data->torque_clamp_last_cycles = cycles;
    if(cycles > data->torque_clamp_max_cycles)
    {
        data->torque_clamp_max_cycles = cycles;
    }
    if(dwt_available && (us >= ECU_TORQUE_CLAMP_SOFT_BUDGET_US))
    {
        count(&data->torque_clamp_soft_overrun_count);
    }
    if(!late)
    {
        data->torque_clamp_consecutive_overruns = 0u;
        return false;
    }
    count(&data->torque_clamp_deadline_overrun_count);
    count(&data->torque_clamp_consecutive_overruns);
    /* Several misses in a row latch a fault that the error task sees; it takes
     * Firmware_OK away. */
    if(data->torque_clamp_consecutive_overruns >= ECU_TORQUE_CLAMP_OVERRUN_TRIP_COUNT)
    {
        data->torque_clamp_overrun_fault = true;
    }
    return true;
}

/* For the log, once the command is on its way. In flash, like the one above. */
static __attribute__((noinline)) void note_torque(app_data_t *data, const torque_in_t *in,
                                                  const torque_out_t *out)
{
    /* An inverter that is not ready is no fault here, it has its own name. */
    const bool fault = (ecu_fault_flags(data, ECU_FAULTS_CUT_TORQUE) &
                        ~(uint32_t)ECU_FAULT_CM200_NOT_READY) != 0u;
    uint32_t lowered;
    const torque_by_t by = torque_chain_explain(in, out, fault, &lowered);

    torque_log_t *log = &data->torque_log;
    taskENTER_CRITICAL();
    log->pedal_0p1nm = out->pedal_0p1nm;
    log->inverter_0p1nm = out->inverter_0p1nm;
    log->ceiling_0p1nm = out->target_0p1nm;
    log->ramp_0p1nm = out->ramp_0p1nm;
    log->battery_0p1nm = out->command_0p1nm;
    log->by = (uint8_t)by;
    for(uint32_t i = 0u; i < TORQUE_BY_COUNT; i++)
    {
        if((lowered & (1u << i)) != 0u) log->lowered[i]++;
    }
    taskEXIT_CRITICAL();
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
    torque_state_t chain;
    torque_chain_init(&chain);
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
        data->lift_pedal = torque_ok && pedal_release_needed;

        torque_in_t in = {
            .torque_ok = torque_ok,
            .lift_pedal_first = pedal_release_needed,
            .pedal_percent = (uint8_t)data->throttle,
            .cycle_ms = cycle_ms,
        };
        torque_out_t out;
        take_snapshot(data, &in);
        const bool dwt_available = stm32f767_cycle_counter_available();
        const uint32_t start_cycles = stm32f767_cycle_counter_read();
        torque_chain_run(&in, &chain, &out);
        const uint32_t cycles = dwt_available ?
            (uint32_t)(stm32f767_cycle_counter_read() - start_cycles) : 0u;
        if(out.gate_open)
        {
            if(note_chain_time(data, cycles, dwt_available, entry))
            {
                torque_chain_too_late(&in, &chain, &out);
            }
            const ecu_torque_clamp_output_t *battery = &out.contract.candidate;
            data->torque_clamp_steady_calls = battery->steady_model_calls;
            data->torque_clamp_transition_calls = battery->transition_model_calls;
            data->torque_clamp_cells_evaluated = battery->torque_cells_evaluated;
            data->battery_authority_state = (uint8_t)battery->battery_authority_state;
            if(!out.valid)
            {
                data->torque_clamp_reason = (uint8_t)ECU_CLAMP_REASON_CALIBRATION_INVALID;
            }
        }
        else if(data->current_model_residual_fault)
        {
            data->torque_clamp_reason = (uint8_t)ECU_CLAMP_REASON_CURRENT_MODEL_RESIDUAL;
        }
        last_cycle.torque_active = out.gate_open;
        data->cm200_target_torque_0p1nm = out.target_0p1nm;
        data->torque_clamp_output_valid = out.valid;

        canbus_tx_request_t tx_request;
        memset(&tx_request, 0, sizeof(tx_request));
        tx_request.packet.id = CM_CANBUS_ID;
        if(out.command_0p1nm == 0)
        {
            ecu_cm200_build_disable_packet(tx_request.packet.data);
        }
        else
        {
            ecu_cm200_build_torque_packet(tx_request.packet.data, out.command_0p1nm);
        }
        if(out.valid)
        {
            tx_request.torque_contract = out.contract;
            tx_request.torque_contract_valid = true;
        }

        /* Latest-value mailbox: a newer disable replaces any older unsent
         * positive torque. Actual committed state is updated by CAN task only. */
        if(canbus_queue_tx(&data->board.canbus, &tx_request) != HAL_OK)
        {
            data->canbus_tx_fault = true;
        }
        note_torque(data, &in, &out);

        last_cycle.commanded_percent = data->throttle;
        last_cycle.was_event = wait_for_cycle(data, entry, &last_cycle);
    }
}
