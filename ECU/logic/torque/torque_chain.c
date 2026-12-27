/* torque_chain.c - see torque_chain.h. Author: Mahad Faisal* (2026) */
#include "logic/torque/torque_chain.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#include "logic/faults/ecu_safety.h"
#include "logic/pedals/ecu_pedal_curve.h"
#include "logic/pedals/ecu_pedal_event.h"

int16_t torque_nm_to_0p1nm(float torque_nm)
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
    /* The battery step already rounded toward zero. Round only to recover the intended
     * integer from its binary floating-point representation. */
    return (int16_t)lrintf(scaled);
}

static uint32_t ms_to_us(uint32_t ms)
{
    return (ms > (UINT32_MAX / 1000u)) ? UINT32_MAX : (ms * 1000u);
}

/* 1 */
static bool step_gate(const torque_in_t *in, torque_state_t *state)
{
    return !ECU_OUTPUTS_INHIBITED &&
           ecu_cm200_update_unlock(in->torque_ok && !in->lift_pedal_first,
                                   &state->unlock_cycles);
}

/* 2 */
static int16_t step_pedal(const torque_in_t *in)
{
    return ecu_pedal_torque_request(in->pedal_percent, PEDAL_FULL_TORQUE_0P1NM,
                                    ECU_PEDAL_SQUARED != 0);
}

/* 3 */
static int16_t step_inverter(const torque_in_t *in, int16_t torque_0p1nm)
{
    if((torque_0p1nm <= 0) || !in->available_fresh || (in->available_0p1nm <= 0))
    {
        return 0;
    }
    return (torque_0p1nm > in->available_0p1nm) ? in->available_0p1nm : torque_0p1nm;
}

/* 4 */
static int16_t step_ceiling(int16_t torque_0p1nm)
{
    if(ECU_PACK_60S && (torque_0p1nm > ECU_WHEELS_UP_MOTORING_CEILING_0P1NM))
    {
        return ECU_WHEELS_UP_MOTORING_CEILING_0P1NM;
    }
    return torque_0p1nm;
}

/* 5. For comfort: the battery step may cut below it at once. */
static int16_t step_ramp(const torque_in_t *in, const torque_state_t *state, int16_t torque_0p1nm)
{
    return ecu_torque_slew_limit(
        state->ramp_0p1nm, torque_0p1nm,
        ecu_pedal_slew_step(ECU_TORQUE_RISE_STEP_0P1NM, in->cycle_ms),
        ecu_pedal_slew_step(ECU_TORQUE_FALL_STEP_0P1NM, in->cycle_ms));
}

static ecu_torque_clamp_input_t battery_input(const torque_in_t *in, int16_t torque_0p1nm)
{
    const bool no_torque =
        (in->state_fresh && !in->inverter_enabled) ||
        (in->torque_feedback_fresh &&
         (abs(in->torque_feedback_0p1nm) <= (int16_t)(in->zero_torque_nm * 10.0f)));

    return (ecu_torque_clamp_input_t){
        .requested_torque_nm = (float)torque_0p1nm * 0.1f,
        .motor_speed_rpm = (float)in->speed_rpm,
        .dc_bus_voltage_v = (float)in->dc_bus_0p1v * 0.1f,
        .inverter_temp_c = (float)in->inverter_temp_0p1c * 0.1f,
        .motor_temp_c = (float)in->motor_temp_0p1c * 0.1f,
        .cm200_positive_cap_nm = (float)in->available_0p1nm * 0.1f,
        .cm200_negative_cap_nm = (float)in->regen_available_0p1nm * 0.1f,
        .dcl_a = in->discharge_limit_a,
        .ccl_a = in->charge_limit_a,
        .now_us = in->now_ms * 1000u,
        .motor_speed_age_us = ms_to_us(in->speed_age_ms),
        .dc_bus_voltage_age_us = ms_to_us(in->dc_bus_age_ms),
        .inverter_temp_age_us = ms_to_us(in->temperature_age_ms),
        .motor_temp_age_us = ms_to_us(in->temperature_age_ms),
        .speed_generation = in->speed_generation,
        .vdc_generation = in->dc_bus_generation,
        .temperature_generation = in->temperature_generation,
        .capability_generation = in->available_generation,
        .authority_received_ms = in->ams_limit_received_ms,
        .calibration_generation = in->calibration->generation,
        .authority_counter = in->ams_limit_counter,
        .discharge_authorized = in->discharge_authorized,
        .charge_authorized = in->charge_authorized,
        .authority_valid = in->ams_limit_valid,
        .operating_point_valid = in->inverter_ready && (in->dc_bus_0p1v > 0),
        .physical_zero_confirmed = no_torque,
    };
}

/* 6 with the measured battery current. No model, motoring only. */
static void limit_by_measurement(const torque_in_t *in, const ecu_torque_clamp_input_t *point,
                                 ecu_torque_clamp_output_t *out)
{
    memset(out, 0, sizeof(*out));
    out->selected_torque_nm = ecu_char_select_torque(
        &in->limiter, point->requested_torque_nm,
        (float)ECU_WHEELS_UP_MOTORING_CEILING_0P1NM * 0.1f, point->cm200_positive_cap_nm,
        point->authority_valid, point->discharge_authorized, point->dcl_a, in->current_fresh);
    out->selected_nonzero = out->selected_torque_nm != 0.0f;
    out->reason =
        (point->requested_torque_nm <= 0.0f) ? ECU_CLAMP_REASON_ZERO_REQUEST :
        (!point->authority_valid || !point->discharge_authorized) ?
            ECU_CLAMP_REASON_AUTHORITY_INVALID :
        (out->selected_torque_nm < point->requested_torque_nm) ? ECU_CLAMP_REASON_CURRENT_LIMIT :
        ECU_CLAMP_REASON_NONE;
    out->computation_timestamp_us = point->now_us;
    out->speed_generation = point->speed_generation;
    out->vdc_generation = point->vdc_generation;
    out->temperature_generation = point->temperature_generation;
    out->capability_generation = point->capability_generation;
    out->calibration_generation = point->calibration_generation;
    out->output_valid = true;
}

/* 6 */
static bool step_battery(const torque_in_t *in, const ecu_torque_clamp_input_t *point,
                         ecu_torque_clamp_output_t *out)
{
    if(ECU_MEASURED_CURRENT_LIMITER)
    {
        limit_by_measurement(in, point, out);
        return true;
    }
    return ecu_torque_clamp_run(point, in->calibration, &in->clamp_state, out);
}

static void finish(torque_state_t *state, torque_out_t *out)
{
    out->contract.valid = out->valid;
    out->command_0p1nm = out->valid ?
        torque_nm_to_0p1nm(out->contract.candidate.selected_torque_nm) : 0;
    if(out->command_0p1nm == 0)
    {
        /* Zero does not wait for the ramp. */
        state->ramp_0p1nm = 0;
    }
}

void torque_chain_init(torque_state_t *state)
{
    state->ramp_0p1nm = 0;
    state->unlock_cycles = ECU_CM200_DISABLE_UNLOCK_CYCLES;
}

void torque_chain_run(const torque_in_t *in, torque_state_t *state, torque_out_t *out)
{
    memset(out, 0, sizeof(*out));
    out->gate_open = step_gate(in, state);
    if(!out->gate_open)
    {
        /* A fault doesn't wait for the ramp either. */
        state->ramp_0p1nm = 0;
        return;
    }

    out->pedal_0p1nm = step_pedal(in);
    out->inverter_0p1nm = step_inverter(in, out->pedal_0p1nm);
    out->target_0p1nm = step_ceiling(out->inverter_0p1nm);
    out->ramp_0p1nm = step_ramp(in, state, out->target_0p1nm);
    state->ramp_0p1nm = out->ramp_0p1nm;

    out->contract.input_snapshot = battery_input(in, out->ramp_0p1nm);
    out->valid = step_battery(in, &out->contract.input_snapshot, &out->contract.candidate) &&
                 out->contract.candidate.output_valid;
    finish(state, out);
}

void torque_chain_too_late(const torque_in_t *in, torque_state_t *state, torque_out_t *out)
{
    if(!out->valid)
    {
        return;
    }
    out->too_late = true;
    ecu_torque_clamp_force_static_zero(&out->contract.input_snapshot, in->calibration,
                                       &in->clamp_state, ECU_CLAMP_REASON_DEADLINE_OVERRUN,
                                       &out->contract.candidate);
    out->valid = out->contract.candidate.output_valid;
    finish(state, out);
}

/* Step 6 applies the ceiling and the inverter limit once more: which of the three was it? */
static torque_by_t battery_step_cause(const torque_in_t *in, const torque_out_t *out)
{
    int32_t without_battery = out->ramp_0p1nm;
    torque_by_t cause = TORQUE_BY_BATTERY_LIMIT;
    const int16_t ceiling_0p1nm = step_ceiling(out->ramp_0p1nm);
    if(ceiling_0p1nm < without_battery)
    {
        without_battery = ceiling_0p1nm;
        cause = TORQUE_BY_CEILING;
    }
    if(in->available_0p1nm < without_battery)
    {
        without_battery = (in->available_0p1nm > 0) ? in->available_0p1nm : 0;
        cause = TORQUE_BY_INVERTER_LIMIT;
    }
    return (out->command_0p1nm < without_battery) ? TORQUE_BY_BATTERY_LIMIT : cause;
}

torque_by_t torque_chain_explain(const torque_in_t *in, const torque_out_t *out, bool fault,
                                 uint32_t *lowered)
{
    torque_by_t by = TORQUE_BY_PEDAL;
    *lowered = 0u;
    if(!out->gate_open)
    {
        by = in->torque_ok ? (in->lift_pedal_first ? TORQUE_BY_LIFT_PEDAL : TORQUE_BY_NOT_READY) :
             fault ? TORQUE_BY_FAULT : TORQUE_BY_NOT_READY;
        if(step_pedal(in) > 0) *lowered |= 1u << by;
        return by;
    }
    if(out->inverter_0p1nm < out->pedal_0p1nm)
    {
        by = TORQUE_BY_INVERTER_LIMIT;
        *lowered |= 1u << by;
    }
    if(out->target_0p1nm < out->inverter_0p1nm)
    {
        by = TORQUE_BY_CEILING;
        *lowered |= 1u << by;
    }
    if(out->ramp_0p1nm != out->target_0p1nm)
    {
        by = TORQUE_BY_RAMP;
        if(out->ramp_0p1nm < out->target_0p1nm) *lowered |= 1u << by;
    }
    if(out->command_0p1nm < out->ramp_0p1nm)
    {
        by = out->too_late ? TORQUE_BY_TOO_LATE : battery_step_cause(in, out);
        *lowered |= 1u << by;
    }
    return by;
}

/* 7 with the measured battery current. */
static void last_check_by_measurement(const ecu_torque_clamp_output_t *candidate,
                                      const torque_last_in_t *in, float *torque_nm,
                                      ecu_torque_clamp_reason_t *reason)
{
    *torque_nm = 0.0f;
    if(!candidate->output_valid)
    {
        *reason = ECU_CLAMP_REASON_INPUT_INVALID;
        return;
    }
    if(candidate->selected_torque_nm == 0.0f)
    {
        *reason = candidate->reason;
        return;
    }
    const ecu_torque_commit_verification_t *v = &in->now;
    const ecu_char_limiter_t *lim = in->limiter;
    if(!v->authority_valid || !v->discharge_authorized ||
       !isfinite(v->dcl_a) || (v->dcl_a <= 0.0f))
    {
        *reason = ECU_CLAMP_REASON_AUTHORITY_INVALID;
    }
    else if(!v->safety_gate_valid || !in->current_fresh)
    {
        *reason = ECU_CLAMP_REASON_INPUT_INVALID;
    }
    else if(lim->fault_latched)
    {
        *reason = ECU_CLAMP_REASON_CURRENT_MODEL_RESIDUAL;
    }
    else if((uint32_t)(v->commit_timestamp_us -
                       candidate->computation_timestamp_us) >
            ECU_CHAR_MAX_CONTRACT_AGE_US)
    {
        *reason = ECU_CLAMP_REASON_DEADLINE_OVERRUN;
    }
    else if((candidate->selected_torque_nm < 0.0f) ||
            (candidate->selected_torque_nm > v->cm200_positive_cap_nm))
    {
        *reason = ECU_CLAMP_REASON_CM200_CAPABILITY_CHANGED;
    }
    else
    {
        const float limit_a = ecu_char_effective_limit_a(ECU_CHAR_CURRENT_LIMIT_A,
                                                          v->dcl_a);
        float cap_nm = lim->torque_limit_nm;
        if(limit_a < lim->ceiling_current_a)
        {
            float predicted_nm = lim->predicted_ceiling_nm *
                                 (limit_a / lim->ceiling_current_a);
            const float current_a = fabsf(lim->last_measured_a);
            if(current_a > limit_a && current_a <= lim->ceiling_current_a)
            {
                predicted_nm *= ECU_CHAR_OVER_FRACTION / ECU_CHAR_TARGET_FRACTION;
            }
            cap_nm = fminf(cap_nm, predicted_nm);
        }
        if(candidate->selected_torque_nm > cap_nm)
        {
            *torque_nm = ecu_char_quantize_torque_down(cap_nm);
            *reason = ECU_CLAMP_REASON_LATE_AUTHORITY_TIGHTENING;
        }
        else
        {
            *torque_nm = candidate->selected_torque_nm;
            *reason = candidate->reason;
        }
    }
}

/* 7. Zero always passes. */
void torque_chain_last_check(const ecu_torque_clamp_output_t *candidate, const torque_last_in_t *in,
                             float *torque_nm, ecu_torque_clamp_reason_t *reason)
{
    if(ECU_MEASURED_CURRENT_LIMITER)
    {
        last_check_by_measurement(candidate, in, torque_nm, reason);
        return;
    }
    (void)ecu_torque_clamp_commit_reverify(candidate, &in->now, torque_nm, reason);
}
