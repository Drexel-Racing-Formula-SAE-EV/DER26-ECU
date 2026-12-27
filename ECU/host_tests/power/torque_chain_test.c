/* torque_chain.c against the code it came from (ECU 9107957, apps_task.c and canbus_task.c), which is frozen
 * below: random inputs, invalid numbers and values exactly at a limit. Built once with the
 * measured-current limiter and once with the current model. Author: Mahad Faisal* (2026) */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define main unused_torque_clamp_main
#include "torque_clamp_test.c"
#undef main
#include "logic/faults/ecu_safety.h"
#include "logic/pedals/ecu_pedal_curve.h"
#include "logic/pedals/ecu_pedal_event.h"
#include "logic/torque/torque_chain.h"

/* ---------------------------------------------------------------- the old code */
typedef struct
{
    int16_t slew_torque_0p1nm;
    uint8_t disable_unlock_cycles;
} old_state_t;

typedef struct
{
    bool active, valid;
    int16_t target, command;
    ecu_torque_clamp_input_t in;
    ecu_torque_clamp_output_t out;
} old_out_t;

static uint32_t age_ms_to_us(uint32_t age_ms)
{
    return (age_ms > (UINT32_MAX / 1000u)) ? UINT32_MAX : (age_ms * 1000u);
}

static int16_t old_nm_to_0p1nm(float torque_nm)
{
    const float scaled = torque_nm * 10.0f;
    if(scaled >= 32767.0f) return INT16_MAX;
    if(scaled <= -32768.0f) return INT16_MIN;
    return (int16_t)lrintf(scaled);
}

static int16_t old_cm200_clamp_motoring_torque(const torque_in_t *s, int16_t requested_0p1nm)
{
    if((requested_0p1nm <= 0) || !s->available_fresh || (s->available_0p1nm <= 0)) return 0;
    if(requested_0p1nm > s->available_0p1nm) return s->available_0p1nm;
    return requested_0p1nm;
}

static void old_run(const torque_in_t *s, old_state_t *st, bool late, old_out_t *o)
{
    memset(o, 0, sizeof(*o));
    const bool torque_allowed = s->torque_ok && !s->lift_pedal_first;
    if(!(!ECU_OUTPUTS_INHIBITED &&
         ecu_cm200_update_unlock(torque_allowed, &st->disable_unlock_cycles)))
    {
        st->slew_torque_0p1nm = 0;
        return;
    }
    o->active = true;
    const int16_t target_torque_0p1nm =
        ecu_pedal_torque_request(s->pedal_percent, PEDAL_FULL_TORQUE_0P1NM, ECU_PEDAL_SQUARED != 0);
    int16_t capability_limited_0p1nm = old_cm200_clamp_motoring_torque(s, target_torque_0p1nm);
#if ECU_PACK_60S
    if(capability_limited_0p1nm > ECU_WHEELS_UP_MOTORING_CEILING_0P1NM)
    {
        capability_limited_0p1nm = ECU_WHEELS_UP_MOTORING_CEILING_0P1NM;
    }
#endif
    o->target = capability_limited_0p1nm;
    st->slew_torque_0p1nm = ecu_torque_slew_limit(
        st->slew_torque_0p1nm,
        capability_limited_0p1nm,
        ecu_pedal_slew_step(ECU_TORQUE_RISE_STEP_0P1NM, s->cycle_ms),
        ecu_pedal_slew_step(ECU_TORQUE_FALL_STEP_0P1NM, s->cycle_ms));
    const float zero_confirm_nm = s->zero_torque_nm;
    const bool physical_zero_confirmed =
        (s->state_fresh && !s->inverter_enabled) ||
        (s->torque_feedback_fresh &&
         (abs(s->torque_feedback_0p1nm) <= (int16_t)(zero_confirm_nm * 10.0f)));
    const ecu_torque_clamp_input_t clamp_input = {
        .requested_torque_nm = (float)st->slew_torque_0p1nm * 0.1f,
        .motor_speed_rpm = (float)s->speed_rpm,
        .dc_bus_voltage_v = (float)s->dc_bus_0p1v * 0.1f,
        .inverter_temp_c = (float)s->inverter_temp_0p1c * 0.1f,
        .motor_temp_c = (float)s->motor_temp_0p1c * 0.1f,
        .cm200_positive_cap_nm = (float)s->available_0p1nm * 0.1f,
        .cm200_negative_cap_nm = (float)s->regen_available_0p1nm * 0.1f,
        .dcl_a = s->discharge_limit_a,
        .ccl_a = s->charge_limit_a,
        .now_us = s->now_ms * 1000u,
        .motor_speed_age_us = age_ms_to_us(s->speed_age_ms),
        .dc_bus_voltage_age_us = age_ms_to_us(s->dc_bus_age_ms),
        .inverter_temp_age_us = age_ms_to_us(s->temperature_age_ms),
        .motor_temp_age_us = age_ms_to_us(s->temperature_age_ms),
        .speed_generation = s->speed_generation,
        .vdc_generation = s->dc_bus_generation,
        .temperature_generation = s->temperature_generation,
        .capability_generation = s->available_generation,
        .authority_received_ms = s->ams_limit_received_ms,
        .calibration_generation = s->calibration->generation,
        .authority_counter = s->ams_limit_counter,
        .discharge_authorized = s->discharge_authorized,
        .charge_authorized = s->charge_authorized,
        .authority_valid = s->ams_limit_valid,
        .operating_point_valid = s->inverter_ready && (s->dc_bus_0p1v > 0),
        .physical_zero_confirmed = physical_zero_confirmed,
    };
    o->in = clamp_input;
#if ECU_MEASURED_CURRENT_LIMITER
    memset(&o->out, 0, sizeof(o->out));
    o->out.selected_torque_nm = ecu_char_select_torque(
        &s->limiter, clamp_input.requested_torque_nm,
        (float)ECU_WHEELS_UP_MOTORING_CEILING_0P1NM * 0.1f, clamp_input.cm200_positive_cap_nm,
        clamp_input.authority_valid, clamp_input.discharge_authorized, clamp_input.dcl_a,
        s->current_fresh);
    o->out.selected_nonzero = o->out.selected_torque_nm != 0.0f;
    o->out.reason =
        (clamp_input.requested_torque_nm <= 0.0f) ? ECU_CLAMP_REASON_ZERO_REQUEST :
        (!clamp_input.authority_valid || !clamp_input.discharge_authorized) ?
            ECU_CLAMP_REASON_AUTHORITY_INVALID :
        (o->out.selected_torque_nm < clamp_input.requested_torque_nm) ?
            ECU_CLAMP_REASON_CURRENT_LIMIT : ECU_CLAMP_REASON_NONE;
    o->out.computation_timestamp_us = clamp_input.now_us;
    o->out.speed_generation = s->speed_generation;
    o->out.vdc_generation = s->dc_bus_generation;
    o->out.temperature_generation = s->temperature_generation;
    o->out.capability_generation = s->available_generation;
    o->out.calibration_generation = clamp_input.calibration_generation;
    o->out.output_valid = true;
    const bool clamp_ok = true;
#else
    const bool clamp_ok = ecu_torque_clamp_run(&clamp_input, s->calibration, &s->clamp_state, &o->out);
#endif
    if(late && clamp_ok && o->out.output_valid)
    {
        ecu_torque_clamp_force_static_zero(&clamp_input, s->calibration, &s->clamp_state,
                                           ECU_CLAMP_REASON_DEADLINE_OVERRUN, &o->out);
    }
    o->valid = clamp_ok && o->out.output_valid;
    if(o->valid)
    {
        o->command = old_nm_to_0p1nm(o->out.selected_torque_nm);
        if(o->command == 0) st->slew_torque_0p1nm = 0;
    }
    else
    {
        st->slew_torque_0p1nm = 0;
    }
}

/* The last check of canbus_task.c with the measured-current limiter. The current model used,
 * and still uses, ecu_torque_clamp_commit_reverify(). */
static void old_last_check(const ecu_char_limiter_t *limiter, bool fresh,
                                 const ecu_torque_clamp_output_t *candidate,
                                 const ecu_torque_commit_verification_t *v,
                                 float *committed_torque_nm,
                                 ecu_torque_clamp_reason_t *reason)
{
    *committed_torque_nm = 0.0f;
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
    if(!v->authority_valid || !v->discharge_authorized ||
       !isfinite(v->dcl_a) || (v->dcl_a <= 0.0f))
    {
        *reason = ECU_CLAMP_REASON_AUTHORITY_INVALID;
    }
    else if(!v->safety_gate_valid || !fresh)
    {
        *reason = ECU_CLAMP_REASON_INPUT_INVALID;
    }
    else if(limiter->fault_latched)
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
        const ecu_char_limiter_t *lim = limiter;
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
            *committed_torque_nm = ecu_char_quantize_torque_down(cap_nm);
            *reason = ECU_CLAMP_REASON_LATE_AUTHORITY_TIGHTENING;
        }
        else
        {
            *committed_torque_nm = candidate->selected_torque_nm;
            *reason = candidate->reason;
        }
    }
}

/* -------------------------------------------------------------- random inputs */
static uint64_t seed = 26;
static uint32_t rnd(uint32_t n)
{
    seed ^= seed << 13; seed ^= seed >> 7; seed ^= seed << 17;
    return (uint32_t)(seed >> 32) % n;
}
static bool odds(uint32_t n) { return rnd(n) == 0u; }
static bool mostly(void) { return !odds(12u); }

static int16_t near_or_any(int16_t value)
{
    return odds(3u) ? (int16_t)rnd(65536u) : (int16_t)(value + (int)rnd(5u) - 2);
}

static float odd_number(float usual)
{
    static const float odd[] = {0.0f, -0.0f, -1.0f, 1e-30f, 1e30f, 0.05f};
    if(!odds(10u)) return usual;
    const uint32_t i = rnd(9u);
    return (i < 6u) ? odd[i] : (i == 6u) ? NAN : (i == 7u) ? INFINITY : -INFINITY;
}

static void random_input(torque_in_t *in, int16_t ramp, const ecu_pack_current_calibration_runtime_t *cal)
{
    memset(in, 0, sizeof(*in));
    in->torque_ok = !odds(40u);
    in->lift_pedal_first = odds(40u);
    in->pedal_percent = (uint8_t)(odds(4u) ? 100u : rnd(101u));
    in->cycle_ms = odds(4u) ? rnd(30u) : 10u;
    in->now_ms = odds(3u) ? rnd(UINT32_MAX) : 100000u + rnd(100000u);
    const int16_t request = (int16_t)((int32_t)in->pedal_percent * PEDAL_FULL_TORQUE_0P1NM / 100);
    in->speed_rpm = odds(20u) ? (int16_t)rnd(65536u) : (int16_t)rnd(6000u);
    in->dc_bus_0p1v = odds(20u) ? (int16_t)rnd(65536u) : (int16_t)(1800u + rnd(1200u));
    in->inverter_temp_0p1c = odds(20u) ? (int16_t)rnd(65536u) : (int16_t)rnd(900u);
    in->motor_temp_0p1c = odds(20u) ? (int16_t)rnd(65536u) : (int16_t)rnd(900u);
    in->torque_feedback_0p1nm = odds(3u) ? (int16_t)(rnd(15u) - 7u) : (int16_t)rnd(65536u);
    in->available_0p1nm = odds(2u) ? 2300 : odds(2u) ? near_or_any(request) : near_or_any(ramp);
    in->regen_available_0p1nm = (int16_t)rnd(65536u);
    in->available_fresh = mostly();
    in->torque_feedback_fresh = mostly();
    in->state_fresh = mostly();
    in->inverter_enabled = mostly();
    in->inverter_ready = mostly();
    in->speed_age_ms = odds(20u) ? UINT32_MAX : rnd(120u);
    in->dc_bus_age_ms = odds(20u) ? UINT32_MAX : rnd(120u);
    in->temperature_age_ms = odds(20u) ? 4294968u - rnd(2u) : rnd(230u);
    in->speed_generation = rnd(9u);
    in->dc_bus_generation = rnd(9u);
    in->temperature_generation = rnd(9u);
    in->available_generation = rnd(9u);
    in->discharge_limit_a = odd_number((float)rnd(1200u) * 0.1f);
    in->charge_limit_a = odd_number((float)rnd(600u) * 0.1f);
    in->ams_limit_received_ms = rnd(UINT32_MAX);
    in->ams_limit_counter = (uint8_t)rnd(16u);
    in->ams_limit_valid = mostly();
    in->discharge_authorized = mostly();
    in->charge_authorized = mostly();
    in->calibration = cal;
    in->zero_torque_nm = 0.5f;
    ecu_torque_clamp_state_init(&in->clamp_state);
    in->clamp_state.path_state = (ecu_torque_path_state_t)rnd(6u);
    in->clamp_state.last_nonzero_committed_sign = (ecu_torque_sign_t)rnd(3u);
    in->clamp_state.raw_committed_torque_nm = odd_number((float)ramp * 0.1f);
    in->clamp_state.normalized_zero = odds(3u);
    in->clamp_state.physical_zero_confirmed = odds(2u);
#if ECU_MEASURED_CURRENT_LIMITER
    ecu_char_limiter_init(&in->limiter);
    in->limiter.torque_limit_nm = odd_number(odds(3u) ? (float)(ramp + (int)rnd(3u) - 1) * 0.1f :
                                             odds(2u) ? 150.0f : (float)rnd(150000u) * 0.001f);
    in->limiter.fault_latched = odds(40u);
    in->current_fresh = mostly();
#endif
}

static bool same_float(float a, float b) { return memcmp(&a, &b, sizeof(a)) == 0; }

/* What changes between the pedal task and the mailbox: usually nothing. Returns whether
 * torque got through. */
static bool last_check_same(const torque_in_t *in, const ecu_torque_clamp_output_t *candidate)
{
    const int16_t torque_0p1nm = torque_nm_to_0p1nm(candidate->selected_torque_nm);
    ecu_char_limiter_t limiter = in->limiter;
    limiter.fault_latched = odds(30u);
    limiter.torque_limit_nm = odds(3u) ? odd_number((float)near_or_any(torque_0p1nm) * 0.1f) : 150.0f;
    limiter.ceiling_current_a = odd_number((float)rnd(100u));
    limiter.predicted_ceiling_nm = odd_number((float)rnd(300u));
    limiter.last_measured_a = odd_number((float)rnd(200u) - 100.0f);
    const torque_last_in_t now = {
        .now = {
            .dcl_a = odd_number(odds(3u) ? (float)rnd(100u) : in->discharge_limit_a),
            .cm200_positive_cap_nm = odd_number(odds(3u) ? (float)near_or_any(torque_0p1nm) * 0.1f : 150.0f),
            .speed_generation = in->speed_generation + odds(20u),
            .vdc_generation = in->dc_bus_generation,
            .temperature_generation = in->temperature_generation,
            .capability_generation = in->available_generation + odds(20u),
            .calibration_generation = in->calibration->generation,
            .commit_timestamp_us = candidate->computation_timestamp_us +
                (odds(4u) ? ECU_CHAR_MAX_CONTRACT_AGE_US + rnd(3u) - 1u : rnd(10000u)),
            .discharge_authorized = mostly(),
            .charge_authorized = mostly(),
            .authority_valid = mostly(),
            .calibration_valid = mostly(),
            .safety_gate_valid = mostly(),
            .physical_zero_confirmed = odds(2u),
        },
        .limiter = &limiter,
        .current_fresh = mostly(),
    };
    float old_nm = 0.0f, new_nm = 0.0f;
    ecu_torque_clamp_reason_t old_reason = candidate->reason, new_reason = candidate->reason;
    if(ECU_MEASURED_CURRENT_LIMITER)
    {
        old_last_check(&limiter, now.current_fresh, candidate, &now.now, &old_nm, &old_reason);
    }
    else
    {
        (void)ecu_torque_clamp_commit_reverify(candidate, &now.now, &old_nm, &old_reason);
    }
    torque_chain_last_check(candidate, &now, &new_nm, &new_reason);
    if(!same_float(old_nm, new_nm) || (old_reason != new_reason) ||
       !(new_nm <= fmaxf(candidate->selected_torque_nm, 0.0f)))
    {
        printf("FAIL last check: candidate %f Nm, old %f reason %d, new %f reason %d\n",
               (double)candidate->selected_torque_nm, (double)old_nm, old_reason, (double)new_nm, new_reason);
        exit(1);
    }
    return new_nm > 0.0f;
}

/* The name for the log. A step really set the torque if taking away only that one limit
 * gives more. before: the state in which the run started. */
static void check_name(const torque_in_t *in, const torque_state_t *before, const torque_out_t *out,
                       bool late, uint32_t named[TORQUE_BY_COUNT])
{
    uint32_t lowered;
    const bool fault = odds(2u);
    const torque_by_t by = torque_chain_explain(in, out, fault, &lowered);
    named[by]++;
    bool ok = (by < TORQUE_BY_CHANGED_BEFORE_SEND);
    if(!out->gate_open)
    {
        ok = by == ((!in->torque_ok && fault) ? TORQUE_BY_FAULT :
                    (in->torque_ok && in->lift_pedal_first) ? TORQUE_BY_LIFT_PEDAL : TORQUE_BY_NOT_READY);
    }
    else if(late && (out->ramp_0p1nm > 0) && out->too_late)
    {
        ok = by == TORQUE_BY_TOO_LATE;
    }
    else if(by == TORQUE_BY_PEDAL)
    {
        ok = (out->command_0p1nm == out->pedal_0p1nm) && (lowered == 0u);
    }
#if ECU_MEASURED_CURRENT_LIMITER
    else if((by == TORQUE_BY_BATTERY_LIMIT) || (out->command_0p1nm < out->ramp_0p1nm))
    {
        torque_in_t free = *in;
        torque_state_t state = *before;
        torque_out_t more;
        ecu_char_limiter_init(&free.limiter);
        free.limiter.torque_limit_nm = 1000.0f;
        free.current_fresh = free.ams_limit_valid = free.discharge_authorized = true;
        free.discharge_limit_a = 100.0f;
        torque_chain_run(&free, &state, &more);
        ok = (by == TORQUE_BY_BATTERY_LIMIT) == (more.command_0p1nm > out->command_0p1nm);
        if(by == TORQUE_BY_INVERTER_LIMIT)
        {
            free.available_0p1nm = 2000;
            state = *before;
            torque_chain_run(&free, &state, &more);
            ok = ok && (more.command_0p1nm > out->command_0p1nm);
        }
    }
#endif
    if(!ok)
    {
        printf("FAIL name of the step: %d for %d %d %d %d %d (0.1 Nm), inverter limit %d\n", by,
               out->pedal_0p1nm, out->inverter_0p1nm, out->target_0p1nm, out->ramp_0p1nm,
               out->command_0p1nm, in->available_0p1nm);
        exit(1);
    }
}

int main(int argc, char **argv)
{
    const uint32_t runs = (argc > 1) ? (uint32_t)strtoul(argv[1], NULL, 0) : 1000000u;
    ecu_pack_current_calibration_t cal = calibration();
    for(uint16_t i = 0u; i < cal.transition_cell_count; i++)
    {
        cal.transition_cells[i].regions[0].absolute_pack_current_a.min_a = -1.0f;
    }
    cal.crc32 = ecu_pack_current_calibration_crc32(&cal);
    const ecu_pack_current_calibration_runtime_t good = qualify(&cal);
    ecu_pack_current_calibration_runtime_t bad;
    memset(&bad, 0, sizeof(bad));

    torque_state_t state;
    torque_chain_init(&state);
    old_state_t old_state = {0, ECU_CM200_DISABLE_UNLOCK_CYCLES};
    uint32_t driving = 0u, held_above = 0u, late_runs = 0u, invalid = 0u, sent = 0u, named[TORQUE_BY_COUNT] = {0};
    for(uint32_t i = 0u; i < runs; i++)
    {
        torque_in_t in;
        torque_out_t out;
        old_out_t old;
        if(odds(3u))
        {
            state.ramp_0p1nm = (int16_t)rnd(PEDAL_FULL_TORQUE_0P1NM + 1u);
            old_state.slew_torque_0p1nm = state.ramp_0p1nm;
        }
        random_input(&in, state.ramp_0p1nm, odds(200u) ? &bad : &good);
        const bool late = odds(50u);
        old_run(&in, &old_state, late, &old);
        const torque_state_t before = state;
        torque_chain_run(&in, &state, &out);
        if(late && out.gate_open) torque_chain_too_late(&in, &state, &out);

        const ecu_torque_clamp_output_t *a = &old.out, *b = &out.contract.candidate;
        const bool same = (old.active == out.gate_open) && (old.valid == out.valid) &&
            (old.valid == out.contract.valid) && (old.target == out.target_0p1nm) &&
            (old.command == out.command_0p1nm) &&
            (old_state.slew_torque_0p1nm == state.ramp_0p1nm) &&
            (old_state.disable_unlock_cycles == state.unlock_cycles) &&
            same_float(a->selected_torque_nm, b->selected_torque_nm) && (a->reason == b->reason) &&
            (a->battery_authority_state == b->battery_authority_state) &&
            (a->computation_timestamp_us == b->computation_timestamp_us) &&
            (a->steady_model_calls == b->steady_model_calls) &&
            (a->capability_generation == b->capability_generation) &&
            (a->zero_fallback_valid == b->zero_fallback_valid) &&
            same_float(a->steady_current_a.max_a, b->steady_current_a.max_a) &&
            same_float(old.in.requested_torque_nm, out.contract.input_snapshot.requested_torque_nm) &&
            (old.in.physical_zero_confirmed == out.contract.input_snapshot.physical_zero_confirmed) &&
            (old.in.motor_temp_age_us == out.contract.input_snapshot.motor_temp_age_us);
        if(!same)
        {
            printf("FAIL torque chain, run %u: old %d/%d 0.1 Nm reason %d, new %d/%d reason %d\n",
                   (unsigned)i, old.target, old.command, a->reason, out.target_0p1nm,
                   out.command_0p1nm, b->reason);
            return 1;
        }
        check_name(&in, &before, &out, late, named);
        sent += out.valid && last_check_same(&in, &out.contract.candidate);
        driving += (out.command_0p1nm > 0);
        held_above += (state.ramp_0p1nm > out.target_0p1nm);
        late_runs += late && out.gate_open;
        invalid += out.gate_open && !out.valid;
        assert(out.command_0p1nm <= PEDAL_FULL_TORQUE_0P1NM && out.command_0p1nm >= 0);
    }
    for(uint32_t i = 0u; i < TORQUE_BY_CHANGED_BEFORE_SEND; i++)
    {
        /* The pedal curve ends at the ceiling, so step 4 never lowers anything today. */
        assert((named[i] > 0u) || (i == TORQUE_BY_CEILING));
    }
    assert(driving > runs / 100u && held_above > runs / 1000u && late_runs > runs / 1000u && sent > runs / 1000u);
    printf("PASS torque chain, %s: %u runs like the old code, %u with torque, %u after the "
           "last check, %u with the ramp above the target, %u too late, %u without a usable result\n",
           ECU_MEASURED_CURRENT_LIMITER ? "measured current" : "current model", (unsigned)runs,
           (unsigned)driving, (unsigned)sent, (unsigned)held_above, (unsigned)late_runs, (unsigned)invalid);
    return 0;
}
