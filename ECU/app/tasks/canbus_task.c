/**
 * @file canbus_task.c
 * @author Mahad Faisal* (current implementation, 2026)
 * @note First version by Cole Bardin (cab572@drexel.edu)
 * @brief Final CM200 mailbox commit and CAN receive/transmit service.
 */

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "app/can/ecu_broadcast.h"
#include "app/update/ecu_ams_link.h"
#include "app/tasks/canbus_task.h"
#include "app/fault_flags.h"
#include "app/values_table.h"
#include "drivers/canbus.h"
#include "drivers/cm200.h"
#include "logic/faults/ecu_safety.h"
#include "board/stm32f767.h"
#include "drivers/ams_link/ams.h"
#include "shared/diag/task_wait.h"
#include "app/logging/ecu_crash.h"
#include "app/logging/ecu_data_logger.h"
#include "app/logging/logger_guard.h"
#include "logic/torque/ecu_pack_current_calibration.h"
#include "logic/torque/torque_chain.h"

#define CANBUS_COMMAND_WAIT_MS 25u
#define ECU_CRASH_SEND_MS 3000u
#define ECU_CRASH_FRAME_PERIOD_MS 50u

static const ecu_current_residual_config_t current_residual_config = {
    .trip_samples = 3u,
    .clear_samples = 20u,
    .source_settling_samples = 5u,
    .maximum_measurement_age_us = 200000u,
    .maximum_alignment_error_us = 150000u,
    /* Bench defaults remain zero. Vehicle builds cannot claim residual
     * validation until measured directional uncertainty is supplied through
     * the release-profile macros in ecu_config.h. */
    .measurement_uncertainty_negative_a =
        (float)ECU_CURRENT_RESIDUAL_UNCERTAINTY_NEG_0P1A / 10.0f,
    .measurement_uncertainty_positive_a =
        (float)ECU_CURRENT_RESIDUAL_UNCERTAINTY_POS_0P1A / 10.0f,
    .latch_until_reset = true,
};

void canbus_task_fn(void *arg);

static StaticTask_t canbus_task_tcb;
static StackType_t canbus_task_stack[ECU_STACK_CAN_WORDS];
static TaskHandle_t canbus_task_handle = NULL;

static void encode_cm200_command(uint8_t *packet, uint8_t counter, int16_t torque_0p1nm)
{
    if(torque_0p1nm == 0)
    {
        ecu_cm200_build_disable_packet(packet);
    }
    else
    {
        ecu_cm200_build_torque_packet(packet, torque_0p1nm);
    }
    ecu_cm200_apply_rolling_counter(packet, counter);
}

static ecu_current_interval_t interval_union(ecu_current_interval_t first,
                                              ecu_current_interval_t second)
{
    ecu_current_interval_t result = first;
    if(second.min_a < result.min_a)
    {
        result.min_a = second.min_a;
    }
    if(second.max_a > result.max_a)
    {
        result.max_a = second.max_a;
    }
    return result;
}

static bool safety_gate_valid_locked(const app_data_t *data)
{
    return !ECU_OUTPUTS_INHIBITED &&
           !data->rtd_rearm_required &&
           ams_allows_torque(&data->board.ams) &&
           data->board.cm200.frame[CM200_FRAME_TEMPERATURES_3].valid &&
           data->board.cm200.frame[CM200_FRAME_TEMPERATURES_3].sane &&
           !data->board.cm200.frame[CM200_FRAME_TEMPERATURES_3].stale &&
           cm200_allows_torque(&data->board.cm200) &&
           ecu_torque_allowed(ecu_fault_flags(data, ECU_FAULTS_CUT_TORQUE),
                              data->cascadia_ok, data->rtd_mode);
}

static bool physical_zero_confirmed_locked(const app_data_t *data)
{
    const cm200_frame_health_t *internal =
        &data->board.cm200.frame[CM200_FRAME_INTERNAL_STATES];
    const cm200_frame_health_t *torque =
        &data->board.cm200.frame[CM200_FRAME_TORQUE_TIMER];
    const bool disabled_confirmed = internal->valid && internal->sane &&
                                    !internal->stale &&
                                    !data->board.cm200.inverter_enabled;
    const float threshold_nm = g_ecu_pack_current_calibration.zero_enter_nm;
    const bool feedback_confirmed = torque->valid && torque->sane &&
                                    !torque->stale &&
        (abs(data->board.cm200.torque_feedback_0p1nm) <=
         (int16_t)(threshold_nm * 10.0f));
    return disabled_confirmed || feedback_confirmed;
}

/* What the last check decided for one command, first send and resends. */
typedef struct
{
    const ecu_torque_clamp_output_t *candidate; /* NULL: there was nothing to check */
    float torque_nm;
    int16_t torque_0p1nm;
    float inverter_limit_nm;                    /* at the first send */
    uint32_t first_ms;
    ecu_torque_clamp_reason_t reason;
} last_check_t;

/* Step 7, right before a torque message goes into a mailbox: the queued torque against the
 * values of this moment. Call with interrupts masked. It only compares, so the interrupts
 * are off for a short time. Returns false when the message must not be sent.
 *
 * A resend may keep or lower the torque, never raise it. Two things differ from a first
 * send: its safety gate goes by the ages of the first check before they are renewed, and
 * with the current model the torque goes out again unchanged. */
static bool last_check(app_data_t *data, const canbus_tx_request_t *request, bool resend,
                       last_check_t *check)
{
    if(resend)
    {
        if(check->torque_0p1nm == 0)
        {
            return true;
        }
        if(!safety_gate_valid_locked(data))
        {
            return false;
        }
        if(!ECU_MEASURED_CURRENT_LIMITER)
        {
            return true;
        }
    }

    /* Never the ages that the error task saw. */
    const uint32_t now_ms = HAL_GetTick();
    ams_t *ams = &data->board.ams;
    cm200_t *cm200 = &data->board.cm200;
    ams_update_stale(ams, now_ms);
    cm200_update_stale(cm200, now_ms);
    der26_power_immediate_authority_t limit;
    memset(&limit, 0, sizeof(limit));
    const bool limit_valid = ams_get_immediate_power_authority(ams, now_ms, &limit);

    int16_t inverter_limit_0p1nm = cm200->motor_torque_available_0p1nm;
    if(ECU_PACK_60S && (inverter_limit_0p1nm > ECU_WHEELS_UP_MOTORING_CEILING_0P1NM))
    {
        inverter_limit_0p1nm = ECU_WHEELS_UP_MOTORING_CEILING_0P1NM;
    }
    const float inverter_limit_nm = (float)inverter_limit_0p1nm * 0.1f;
    if(!resend)
    {
        check->first_ms = now_ms;
        check->inverter_limit_nm = inverter_limit_nm;
    }

    const torque_last_in_t in = {
        .now = {
            .dcl_a = limit.discharge.current_limit_a,
            .ccl_a = limit.charge_regen.current_limit_a,
            .cm200_positive_cap_nm = fminf(check->inverter_limit_nm, inverter_limit_nm),
            .cm200_negative_cap_nm = (float)cm200->regen_torque_available_0p1nm * 0.1f,
            .speed_generation = cm200->frame[CM200_FRAME_MOTOR_POSITION].content_generation,
            .vdc_generation = cm200->frame[CM200_FRAME_VOLTAGE].content_generation,
            .temperature_generation = cm200->frame[CM200_FRAME_TEMPERATURES_3].content_generation,
            .capability_generation = cm200->frame[CM200_FRAME_TORQUE_CAPABILITY].content_generation,
            .calibration_generation = data->pack_current_calibration_runtime.generation,
            .commit_timestamp_us = now_ms * 1000u,
            .discharge_authorized = limit.discharge.authorized != 0u,
            .charge_authorized = limit.charge_regen.authorized != 0u,
            .authority_valid = limit_valid,
            .calibration_valid = ecu_pack_current_calibration_runtime_valid(
                &data->pack_current_calibration_runtime),
            .safety_gate_valid = safety_gate_valid_locked(data),
            .physical_zero_confirmed = physical_zero_confirmed_locked(data),
        },
        .limiter = &data->char_limiter,
        .current_fresh =
            ams_slow_current_fresh(ams, now_ms, ECU_CHAR_MAX_MEASUREMENT_AGE_MS) ||
            ams_fast_current_fresh(ams, now_ms, ECU_CHAR_MAX_FAST_AGE_MS),
    };

    float torque_nm = 0.0f;
    ecu_torque_clamp_reason_t reason = ECU_CLAMP_REASON_INPUT_INVALID;
    if(data->current_model_residual_fault)
    {
        /* Zero until the fault clears: no lower torque is known to be safe. */
        reason = ECU_CLAMP_REASON_CURRENT_MODEL_RESIDUAL;
    }
    else if(request->torque_contract_valid && request->torque_contract.valid)
    {
        check->candidate = &request->torque_contract.candidate;
        torque_chain_last_check(check->candidate, &in, &torque_nm, &reason);
        if(!resend && (check->candidate->selected_torque_nm != 0.0f) && (torque_nm == 0.0f))
        {
            canbus_t *canbus = &data->board.canbus;
            if(canbus->commit_rejections != UINT32_MAX) canbus->commit_rejections++;
            canbus->last_rejection_tick = now_ms;
            canbus->last_rejection_reason = (uint32_t)reason;
        }
    }

    const int16_t torque_0p1nm = torque_nm_to_0p1nm(torque_nm);
    if(!resend || (torque_0p1nm < check->torque_0p1nm))
    {
        check->torque_0p1nm = torque_0p1nm;
        check->torque_nm = (float)torque_0p1nm * 0.1f;
        check->reason = reason;
    }
    return true;
}

/* For the log: the torque that was sent, and whether it is less than the pedal task gave. */
static void note_sent_locked(app_data_t *data, const canbus_tx_request_t *request, bool no_request,
                             int16_t sent_0p1nm)
{
    const ecu_torque_command_contract_t *contract = &request->torque_contract;
    const int16_t asked_0p1nm = no_request ? data->torque_log.sent_0p1nm :
        (request->torque_contract_valid && contract->valid) ?
            torque_nm_to_0p1nm(contract->candidate.selected_torque_nm) : 0;
    const bool lowered = sent_0p1nm < asked_0p1nm;
    data->torque_log.changed_before_send = no_request || lowered;
    data->torque_log.sent_0p1nm = sent_0p1nm;
    if(lowered) data->torque_log.lowered[TORQUE_BY_CHANGED_BEFORE_SEND]++;
}

static void publish_prediction_locked(app_data_t *data,
                                      const ecu_torque_clamp_output_t *candidate,
                                      float committed_torque_nm,
                                      uint32_t commit_now_us)
{
    ecu_current_prediction_snapshot_t prediction;
    memset(&prediction, 0, sizeof(prediction));
    prediction.command_timestamp_us = commit_now_us;
    prediction.phase = data->torque_clamp_state.monitor_phase;

    if((candidate != NULL) && candidate->output_valid)
    {
        if((fabsf(committed_torque_nm - candidate->selected_torque_nm) <
            0.0001f) && candidate->selected_nonzero)
        {
            prediction.predicted_pack_current_a = candidate->steady_current_a;
            if(candidate->transition_interval_valid)
            {
                prediction.predicted_pack_current_a = interval_union(
                    prediction.predicted_pack_current_a,
                    candidate->transition_current_a);
            }
            prediction.valid = true;
        }
        else if(committed_torque_nm == 0.0f)
        {
            if((candidate->selected_torque_nm == 0.0f) &&
               candidate->steady_current_a.min_a <=
                   candidate->steady_current_a.max_a)
            {
                prediction.predicted_pack_current_a = candidate->steady_current_a;
                if(candidate->zero_fallback_valid)
                {
                    prediction.predicted_pack_current_a = interval_union(
                        prediction.predicted_pack_current_a,
                        candidate->zero_fallback_transition_current_a);
                }
                prediction.valid = true;
            }
            else if(candidate->zero_fallback_valid)
            {
                prediction.predicted_pack_current_a =
                    candidate->zero_fallback_transition_current_a;
                prediction.valid = true;
            }
        }
    }

    if(!prediction.valid && (committed_torque_nm == 0.0f) &&
       ecu_pack_current_calibration_runtime_valid(
           &data->pack_current_calibration_runtime))
    {
        prediction.predicted_pack_current_a =
            data->pack_current_calibration_runtime.calibration
                ->late_zero_transition_current_a;
        prediction.valid = true;
    }

    data->current_prediction = prediction;
}

#if ECU_MEASURED_CURRENT_LIMITER
/* Characterization replacement for the model residual monitor: a measured-
 * current limiter and hard trip. Its latched fault is published through
 * current_model_residual_fault so every existing removal path applies. */
static void update_characterization_monitor(app_data_t *data, uint32_t now_ms)
{
    der26_power_immediate_authority_t authority;
    memset(&authority, 0, sizeof(authority));

    taskENTER_CRITICAL();
    ams_update_stale(&data->board.ams, now_ms);
    const bool authority_valid = ams_get_immediate_power_authority(
        &data->board.ams, now_ms, &authority);
    const ecu_char_monitor_input_t in = {
        .measured_pack_current_a =
            (float)data->board.ams.pack_current_0p1a * 0.1f,
        .dcl_a = authority.discharge.current_limit_a,
        .committed_torque_nm =
            (float)data->cm200_command_torque_0p1nm * 0.1f,
        .ceiling_nm = (float)ECU_WHEELS_UP_MOTORING_CEILING_0P1NM * 0.1f,
        .current_limit_a = ECU_CHAR_CURRENT_LIMIT_A,
        .torque_feedback_nm =
            (float)data->board.cm200.torque_feedback_0p1nm * 0.1f,
        .motor_speed_rpm = (float)data->board.cm200.motor_speed_rpm,
        .bus_voltage_v = (float)data->board.cm200.dc_bus_voltage_0p1v * 0.1f,
        .operating_point_valid =
            (cm200_frame_age_ms(&data->board.cm200, CM200_FRAME_MOTOR_POSITION, now_ms) <= ECU_CHAR_MAX_POINT_AGE_MS) &&
            (cm200_frame_age_ms(&data->board.cm200, CM200_FRAME_VOLTAGE, now_ms) <= ECU_CHAR_MAX_POINT_AGE_MS),
        .sample_tick_ms = data->board.ams.last_electrical_rx_tick,
        .sample_sequence = data->board.ams.compact_electrical_sequence,
        .now_ms = now_ms,
        .measurement_valid = data->board.ams.current_valid &&
                             data->board.ams.compact_electrical_valid &&
                             data->board.ams.compact_electrical_sane &&
                             !data->board.ams.compact_electrical_stale,
        .fast_current_a = (float)data->board.ams.fast_current_0p1a * 0.1f,
        .fast_sequence = data->board.ams.fast_current_rx_count,
        .fast_tick_ms = data->board.ams.last_fast_current_rx_tick,
        .fast_valid = data->board.ams.current_valid &&
                      data->board.ams.fast_current_valid,
        .authority_valid = authority_valid,
        .discharge_authorized = authority.discharge.authorized != 0u,
    };
    const bool fault = ecu_char_limiter_update(&data->char_limiter, &in);
    data->current_model_residual_fault = fault;
    data->current_residual_violation_count = data->char_limiter.trip_count;
    taskEXIT_CRITICAL();
}
#endif

static void update_current_residual_monitor(app_data_t *data, uint32_t now_ms)
{
#if ECU_MEASURED_CURRENT_LIMITER
    update_characterization_monitor(data, now_ms);
    return;
#endif
    ecu_current_prediction_snapshot_t prediction;
    int16_t measured_0p1a;
    uint32_t measurement_tick_ms;
    uint32_t source_epoch;
    uint32_t measurement_sequence;
    bool measurement_valid;

    bool wait_for_current_diag = false;

    taskENTER_CRITICAL();
    prediction = data->current_prediction;
    measured_0p1a = data->board.ams.pack_current_0p1a;
    measurement_tick_ms = data->board.ams.last_electrical_rx_tick;
    measurement_valid = data->board.ams.current_valid &&
                        data->board.ams.compact_electrical_valid &&
                        data->board.ams.compact_electrical_sane &&
                        !data->board.ams.compact_electrical_stale;
    source_epoch = data->current_source_epoch;
    measurement_sequence = data->board.ams.compact_electrical_sequence;

    if(data->board.ams.current_diag_rx_count != 0u)
    {
        const ams_t *ams = &data->board.ams;
        const bool awaiting_next_diag =
            (int32_t)(ams->last_current_diag_rx_tick - ams->last_electrical_rx_tick) < 0;
        if(!ams->current_diag_valid || !ams->current_diag_sane ||
           ams->current_source == 0u)
        {
            /* A received invalid frame must not keep refreshing the wait. */
            measurement_valid = false;
        }
        else if(!awaiting_next_diag)
        {
            data->current_source_epoch =
                (uint32_t)data->board.ams.current_source_epoch;
            source_epoch = data->current_source_epoch;
            measurement_sequence =
                (uint32_t)data->board.ams.current_sample_sequence_low;
            measurement_tick_ms =
                data->board.ams.current_physical_sample_tick;
        }
        else if(measurement_valid &&
                (uint32_t)(now_ms - ams->current_physical_sample_tick) <=
                (current_residual_config.maximum_measurement_age_us / 1000u))
        {
            /* The 0x68B frame follows 0x681 in the same AMS bundle. Defer one
             * monitor update rather than pairing new current with old source
             * metadata or double-counting the same physical sample. */
            wait_for_current_diag = true;
        }
        else
        {
            measurement_valid = false;
        }
    }
    taskEXIT_CRITICAL();

    if(wait_for_current_diag)
    {
        return;
    }

    const ecu_current_residual_input_t residual_input = {
        .measured_pack_current_a = (float)measured_0p1a * 0.1f,
        .predicted_pack_current_a = prediction.predicted_pack_current_a,
        .phase = prediction.phase,
        .measurement_timestamp_us = measurement_tick_ms * 1000u,
        .command_timestamp_us = prediction.command_timestamp_us,
        .now_us = now_ms * 1000u,
        .source_epoch = source_epoch,
        .measurement_sequence = measurement_sequence,
        .measurement_valid = measurement_valid,
        .prediction_valid = prediction.valid,
    };

    const bool fault = ecu_current_residual_monitor_update(
        &data->current_residual_monitor,
        &residual_input,
        &current_residual_config);
    data->current_model_residual_fault = fault;
    data->current_residual_violation_count =
        data->current_residual_monitor.violation_count;
}

static uint16_t sat_u16_u32(uint32_t value)
{
    return (value > UINT16_MAX) ? UINT16_MAX : (uint16_t)value;
}

static void canbus_try_send_ams_feedback(app_data_t *data,
                                         canbus_t *canbus,
                                         uint32_t now_ms)
{
    if((data == NULL) || (canbus == NULL) || (canbus->hcan == NULL))
    {
        return;
    }
    if((uint32_t)(now_ms - canbus->feedback_last_tx_tick) <
       CANBUS_AMS_FEEDBACK_PERIOD_MS)
    {
        return;
    }

    /* This is observability only. CM200 torque always gets the first TX
     * opportunity in the task. If no mailbox is immediately free, defer the
     * diagnostic frame rather than waiting or perturbing the torque path. */
    if(HAL_CAN_GetTxMailboxesFreeLevel(canbus->hcan) == 0u)
    {
        if(canbus->feedback_tx_deferred_count != UINT32_MAX)
        {
            canbus->feedback_tx_deferred_count++;
        }
        return;
    }

    ecu_data_logger_diag_t logger_diag;
    memset(&logger_diag, 0, sizeof(logger_diag));
    ecu_data_logger_get_diag(&logger_diag);

    canbus_packet_t packet;
    memset(&packet, 0, sizeof(packet));
    packet.id = AMS_ECU_DIAG_FEEDBACK_CAN_ID;
    packet.data[0] = AMS_ECU_DIAG_FEEDBACK_VERSION;
    taskENTER_CRITICAL();
    ams_update_stale(&data->board.ams, HAL_GetTick());
    packet.data[1] = data->board.ams.compact_sequence;
    packet.data[2] = data->board.ams.logger_snapshot_sequence;
    packet.data[3] =
        (uint8_t)((!data->board.ams.stale && data->board.ams.compact_status_valid &&
          data->board.ams.compact_health_valid && !data->board.ams.compact_health_stale &&
          data->board.ams.compact_health_sane &&
          data->board.ams.usable_cell_count == AMS_TOTAL_CELL_COUNT &&
          ams_temperature_coverage_ok(&data->board.ams) ? 1u : 0u) |
                  ((data->board.ams.power_authority_valid &&
                    !data->board.ams.power_authority_stale) ? 2u : 0u) |
                  (data->board.ams.logger_snapshot_complete ? 4u : 0u) |
                  ((logger_diag.raw_dropped != 0u) ? 8u : 0u) |
                  (logger_guard_fault(NULL) ? 16u : 0u) |
                  ((data->side_tasks_stopped != 0u) ? 32u : 0u));

    taskEXIT_CRITICAL();
    uint16_t rx_diag = sat_u16_u32(
        canbus->rx_malformed_count + data->can_rx_overrun_count +
        logger_diag.raw_dropped);
    packet.data[4] = (uint8_t)(rx_diag >> 8u);
    packet.data[5] = (uint8_t)rx_diag;
    uint16_t uptime_s = (uint16_t)((now_ms / 1000u) & 0xFFFFu);
    packet.data[6] = (uint8_t)(uptime_s >> 8u);
    packet.data[7] = (uint8_t)uptime_s;

    HAL_StatusTypeDef status = canbus_send_after_torque(canbus, &packet, false);
    if(status == HAL_OK)
    {
        canbus->feedback_last_tx_tick = now_ms;
        if(canbus->feedback_tx_count != UINT32_MAX)
        {
            canbus->feedback_tx_count++;
        }
    }
    else if(status == HAL_BUSY)
    {
        if(canbus->feedback_tx_deferred_count != UINT32_MAX)
        {
            canbus->feedback_tx_deferred_count++;
        }
    }
    else if(canbus->feedback_tx_error_count != UINT32_MAX)
    {
        canbus->feedback_tx_error_count++;
    }
}

TaskHandle_t canbus_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }

    if(canbus_task_handle == NULL)
    {
        canbus_task_handle = xTaskCreateStatic(canbus_task_fn,
            "CANBus Task", ECU_STACK_CAN_WORDS, (void *)data, CAN_PRIO | portPRIVILEGE_BIT,
            canbus_task_stack, &canbus_task_tcb);
    }
    return canbus_task_handle;
}

/* One lost command changes nothing: the inverter keeps its last command and the
 * next one is at most 10 ms away. Several in a row are a CAN fault. */
static void note_command_lost(app_data_t *data, uint32_t *lost)
{
    taskENTER_CRITICAL();
    cm200_note_command_pending(&data->board.cm200, false, 0u, 0);
    taskEXIT_CRITICAL();
    data->board.canbus.torque_lost++;
    if(*lost < UINT32_MAX)
    {
        (*lost)++;
    }
    if(*lost >= ECU_CM200_COMMAND_LOST_LIMIT)
    {
        data->canbus_tx_fault = true;
        data->cm200_command_torque_0p1nm = 0;
    }
}

/* CAN did not start, or a cancelled torque frame was never confirmed: start the
 * controller again, with torque at zero. */
static void restart_can(app_data_t *data, canbus_t *canbus)
{
    data->cm200_command_torque_0p1nm = 0;
    if(!data->can_start_pending)
    {
        data->rtd_rearm_required = true;
    }
    if(data->can_restart_count != UINT32_MAX)
    {
        data->can_restart_count++;
    }
    if(canbus_restart(canbus) && ecu_can_enable_interrupts())
    {
        /* The first command that gets through clears canbus_hw_fault. */
        data->can_start_pending = false;
        return;
    }
    canbus->started = false;
    data->canbus_hw_fault = true;
    osDelay(CANBUS_RESTART_PERIOD_MS);
}

/* The crash that ended the last run, once. Never waits for a mailbox. */
static void try_send_crash(canbus_t *canbus, uint32_t now_ms)
{
    static uint8_t part;
    static uint32_t sent_ms;
    crash_record_t crash;
    crash_calls_t calls;
    bool is_new = false;
    if((part >= (CRASH_CALLS_PARTS + CRASH_FRAME_PARTS)) || (now_ms < ECU_CRASH_SEND_MS) ||
       ((uint32_t)(now_ms - sent_ms) < ECU_CRASH_FRAME_PERIOD_MS) ||
       !ecu_crash_last(&crash, &is_new) || !is_new ||
       (HAL_CAN_GetTxMailboxesFreeLevel(canbus->hcan) == 0u))
    {
        return;
    }
    canbus_packet_t packet = { .id = ECU_CRASH_CAN_ID };
    if((part == 0u) && !ecu_crash_last_calls(&calls)) part = CRASH_CALLS_PARTS;
    if(part >= CRASH_CALLS_PARTS)
    {
        crash_frame_encode(&crash, (uint8_t)(part - CRASH_CALLS_PARTS), 0u, packet.data);
    }
    else
    {
        (void)ecu_crash_last_calls(&calls);
        crash_calls_encode(&calls, part, 0u, packet.data);
    }
    if(canbus_send_after_torque(canbus, &packet, false) == HAL_OK)
    {
        part++;
        sent_ms = now_ms;
    }
}

void canbus_task_fn(void *arg)
{
    app_data_t *data = (app_data_t *)arg;
    if(data == NULL)
    {
        vTaskDelete(NULL);
        return;
    }

    canbus_t *canbus = &data->board.canbus;

    TickType_t counted = xTaskGetTickCount();
    for(;;)
    {
        task_wait_count(&counted, pdMS_TO_TICKS(CANBUS_COMMAND_WAIT_MS));
        data->can_heartbeat_tick = osKernelGetTickCount();

        /* A FIFO0 overrun/receive fault inhibits torque and RTD. Clear it
         * once the hold has elapsed with no newer fault and protected frames
         * are being accepted again. Checked every cycle, independent of TX
         * health. The ISR re-arms tick and mark on any new fault; the
         * critical section keeps that from racing this clear. */
        taskENTER_CRITICAL();
        if(ecu_can_rx_fault_may_clear(data->canbus_rx_fault,
                                      data->can_rx_fault_tick,
                                      HAL_GetTick(),
                                      CANBUS_RX_FAULT_HOLD_MS,
                                      data->can_rx_fault_accept_mark,
                                      canbus->rx0_accepted_count))
        {
            data->canbus_rx_fault = false;
            if(data->can_rx_recovery_count != UINT32_MAX)
            {
                data->can_rx_recovery_count++;
            }
        }
        taskEXIT_CRITICAL();

        if(canbus->tx_queue == NULL)
        {
            data->canbus_tx_fault = true;
            osDelay(10u);
            continue;
        }

        if(data->can_start_pending || !canbus->started || canbus->tx_outcome_uncertain_latched)
        {
            restart_can(data, canbus);
            update_current_residual_monitor(data, HAL_GetTick());
            continue;
        }

        static uint32_t lost_commands, request_ms;
        canbus_tx_request_t request;
        memset(&request, 0, sizeof(request));
        request.packet.id = CM_CANBUS_ID;
        ecu_cm200_build_disable_packet(request.packet.data);

        const bool no_request = xQueueReceive(canbus->tx_queue, &request,
                                              pdMS_TO_TICKS(CANBUS_COMMAND_WAIT_MS)) != pdPASS;
        canbus_after_torque_close(canbus);
        const uint32_t last_request_ms = request_ms;
        request_ms = HAL_GetTick();
        if(no_request)
        {
            /* APPS task loss must actively replace the last torque command. */
            request.torque_contract_valid = false;
            ecu_cm200_build_disable_packet(request.packet.data);
        }

        const bool wait_dwt_available = stm32f767_cycle_counter_available();
        const uint32_t wait_start_cycles = stm32f767_cycle_counter_read();
        canbus->tx_wait_count++;
        HAL_StatusTypeDef tx_status =
            canbus_wait_tx_ready(canbus, CANBUS_CM200_COMMIT_WAIT_MS);
        if(wait_dwt_available)
        {
            const uint32_t wait_cycles =
                (uint32_t)(stm32f767_cycle_counter_read() - wait_start_cycles);
            canbus->tx_wait_last_cycles = wait_cycles;
            if(wait_cycles > canbus->tx_wait_max_cycles)
            {
                canbus->tx_wait_max_cycles = wait_cycles;
            }
        }
        if(tx_status != HAL_OK)
        {
            /* Bounded mailbox wait is part of the protected commit contract.
             * Expiry never leaves the task blocked: immediately publish the
             * local fail-zero state and let the next available command slot
             * carry a disable frame. */
            if(tx_status == HAL_TIMEOUT)
            {
                canbus->tx_wait_timeout_count++;
            }
            note_command_lost(data, &lost_commands);
            update_current_residual_monitor(data, HAL_GetTick());
            continue;
        }

        if(request.packet.id == CM_CANBUS_ID)
        {
            const uint8_t transmitted_counter = data->cm200_rolling_counter;
            last_check_t check = {0};

            /* Final protected commit: after mailbox wait, freeze CAN RX and
             * task-owned safety state, obtain a coherent latest snapshot,
             * compare cached intervals only, then enqueue the actual packet.
             * Measure this separately from the APPS-side model/search WCET so
             * vehicle evidence covers the interrupt-masked commit window too. */
            const bool commit_dwt_available = stm32f767_cycle_counter_available();
            const uint32_t commit_start_cycles = stm32f767_cycle_counter_read();
            taskENTER_CRITICAL();
            (void)last_check(data, &request, false, &check);
            encode_cm200_command(request.packet.data, transmitted_counter, check.torque_0p1nm);
            uint32_t transmitted_mailbox = 0u;
            tx_status = canbus_transmit_ready_tracked(
                canbus, &request.packet, &transmitted_mailbox);
            cm200_note_command_pending(&data->board.cm200, tx_status == HAL_OK,
                                       transmitted_counter, check.torque_0p1nm);
            taskEXIT_CRITICAL();
            if(commit_dwt_available)
            {
                const uint32_t commit_elapsed_cycles =
                    (uint32_t)(stm32f767_cycle_counter_read() -
                               commit_start_cycles);
                data->torque_commit_last_cycles = commit_elapsed_cycles;
                if(commit_elapsed_cycles > data->torque_commit_max_cycles)
                {
                    data->torque_commit_max_cycles = commit_elapsed_cycles;
                }
            }
            if(data->torque_commit_count != UINT32_MAX)
            {
                data->torque_commit_count++;
            }

            if(tx_status == HAL_OK)
            {
                tx_status = canbus_wait_tx_complete(
                    canbus, transmitted_mailbox,
                    CANBUS_CM200_TX_COMPLETE_TIMEOUT_MS);
                /* Known not sent: the same counter again, after another last check. */
                for(uint32_t k = 0u; (k < ECU_CM200_COMMAND_RESENDS) &&
                    (tx_status == HAL_ERROR) &&
                    ((uint32_t)(HAL_GetTick() - check.first_ms) <
                     CANBUS_CM200_TX_COMPLETE_TIMEOUT_MS); k++)
                {
                    taskENTER_CRITICAL();
                    if(!last_check(data, &request, true, &check))
                    {
                        taskEXIT_CRITICAL();
                        break;
                    }
                    encode_cm200_command(request.packet.data, transmitted_counter,
                                         check.torque_0p1nm);
                    transmitted_mailbox = 0u;
                    tx_status = canbus_transmit_ready_tracked(
                        canbus, &request.packet, &transmitted_mailbox);
                    if(ECU_MEASURED_CURRENT_LIMITER)
                    {
                        cm200_note_command_pending(&data->board.cm200, tx_status == HAL_OK,
                                                   transmitted_counter, check.torque_0p1nm);
                    }
                    taskEXIT_CRITICAL();
                    if(tx_status != HAL_OK)
                    {
                        break;
                    }
                    if(canbus->tx_resend_count != UINT32_MAX)
                    {
                        canbus->tx_resend_count++;
                    }
                    tx_status = canbus_wait_tx_complete(
                        canbus, transmitted_mailbox,
                        CANBUS_CM200_TX_COMPLETE_TIMEOUT_MS);
                }
            }

            if(tx_status == HAL_OK)
            {
                /* Only a real bxCAN RQCP/TXOK callback commits physical
                 * command history, residual prediction or rolling counter. */
                const uint32_t complete_now_ms = HAL_GetTick();
                taskENTER_CRITICAL();
                cm200_note_command_pending(&data->board.cm200, false, 0u, 0);
                cm200_note_command_tx(&data->board.cm200,
                                      transmitted_counter,
                                      check.torque_0p1nm != 0,
                                      check.torque_0p1nm,
                                      complete_now_ms);
                const bool steady_current_consistent =
                    data->current_residual_monitor.latest_sample_valid &&
                    data->current_residual_monitor.latest_sample_within_envelope &&
                    !data->current_residual_monitor.fault_latched;
                ecu_torque_clamp_note_hardware_commit(
                    &data->torque_clamp_state,
                    check.candidate,
                    check.torque_nm,
                    check.reason,
                    complete_now_ms * 1000u,
                    physical_zero_confirmed_locked(data),
                    steady_current_consistent,
                    &data->pack_current_calibration_runtime);
                data->cm200_command_torque_0p1nm = check.torque_0p1nm;
                data->torque_clamp_reason = (uint8_t)check.reason;
                note_sent_locked(data, &request, no_request, check.torque_0p1nm);
                if(check.candidate != NULL)
                {
                    data->battery_authority_state =
                        (check.torque_nm == check.candidate->selected_torque_nm) ?
                        (uint8_t)check.candidate->battery_authority_state :
                        (uint8_t)ECU_BATTERY_AUTHORITY_TORQUE_EXHAUSTED;
                }
                publish_prediction_locked(data, check.candidate,
                                          check.torque_nm,
                                          complete_now_ms * 1000u);
                data->cm200_rolling_counter =
                    ecu_cm200_next_rolling_counter(transmitted_counter);
                taskEXIT_CRITICAL();
            }
        }
        else
        {
            tx_status = canbus_transmit_ready(canbus, &request.packet);
        }

        if(tx_status != HAL_OK)
        {
            note_command_lost(data, &lost_commands);
            update_current_residual_monitor(data, HAL_GetTick());
            continue;
        }

        lost_commands = 0u;
        data->canbus_tx_fault = false;
        if(HAL_CAN_GetState(canbus->hcan) == HAL_CAN_STATE_LISTENING)
        {
            if(data->canbus_hw_fault)
            {
                data->can_recovery_count++;
            }
            (void)HAL_CAN_ResetError(canbus->hcan);
            data->canbus_hw_fault = false;
            data->can_error_code = HAL_CAN_ERROR_NONE;
        }

        /* The rest shares the gap up to the next command, most important first. */
        canbus_after_torque_open(canbus);
        canbus_try_send_ams_feedback(data, canbus, HAL_GetTick());
        ecu_ams_link_tx_poll(canbus);
        try_send_crash(canbus, HAL_GetTick());
        /* After a late command, resent or from a late task, the next one can come at once. */
        const bool on_time = ((uint32_t)(HAL_GetTick() - request_ms) < CANBUS_ON_TIME_MS) &&
                             ((uint32_t)(request_ms - last_request_ms) <= CANBUS_ON_TIME_PERIOD_MS) &&
                             (uxQueueMessagesWaiting(canbus->tx_queue) == 0u);
        ecu_values_answer(canbus, HAL_GetTick(), on_time);
        if(ECU_PI_BROADCAST) ecu_broadcast_send(data, canbus, HAL_GetTick(), on_time);
        update_current_residual_monitor(data, HAL_GetTick());
    }
}
