/* Host tests for the wheels-up characterization limiter. */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "power/ecu_characterization_limiter.h"

#define CEIL 150.0f
#define ILIM 50.0f

static ecu_char_monitor_input_t sample(float amps, float committed_nm,
                                       uint32_t seq, uint32_t now)
{
    ecu_char_monitor_input_t in = {
        .measured_pack_current_a = amps,
        .dcl_a = 200.0f,
        .committed_torque_nm = committed_nm,
        .ceiling_nm = CEIL,
        .current_limit_a = ILIM,
        .sample_tick_ms = now,
        .sample_sequence = seq,
        .now_ms = now,
        .measurement_valid = true,
        .authority_valid = true,
        .discharge_authorized = true,
    };
    return in;
}

static float sel(const ecu_char_limiter_t *l, float req)
{
    return ecu_char_select_torque(l, req, CEIL, 220.0f, true, true, 200.0f, true);
}

int main(void)
{
    ecu_char_limiter_t l;
    ecu_char_monitor_input_t in;

    /* Starts at zero: no torque before the first fresh sample. */
    ecu_char_limiter_init(&l);
    assert(sel(&l, 100.0f) == 0.0f);

    /* Ramp: +2 Nm per new sample, bounded by committed + headroom. */
    float committed = 0.0f;
    uint32_t t = 1000u;
    for(uint32_t seq = 1u; seq <= 200u; seq++, t += 100u)
    {
        in = sample(10.0f, committed, seq, t);
        assert(!ecu_char_limiter_update(&l, &in));
        committed = sel(&l, 200.0f);
        assert(committed <= CEIL);
    }
    assert(fabsf(committed - CEIL) < 0.11f);   /* reaches the 150 Nm ceiling */

    /* Same sequence twice does not move the limit. */
    const float before = l.torque_limit_nm;
    in = sample(10.0f, committed, 200u, t);
    (void)ecu_char_limiter_update(&l, &in);
    assert(l.torque_limit_nm == before);

    /* Back-off above 80 % of the limit (40 A), no trip. */
    in = sample(45.0f, committed, 201u, t += 100u);
    assert(!ecu_char_limiter_update(&l, &in));
    assert(l.torque_limit_nm <= before - ECU_CHAR_LIMIT_STEP_DOWN_NM + 0.01f);
    assert(l.backoff_count == 1u);

    /* DCL below 50 A becomes the limit: 35 A > 0.8 * 30 A backs off. */
    in = sample(35.0f, committed, 202u, t += 100u);
    in.dcl_a = 30.0f;
    assert(ecu_char_limiter_update(&l, &in));   /* 35 A > 30 A DCL: trip */
    assert(l.fault_reason == ECU_CHAR_FAULT_OVERCURRENT);
    assert(sel(&l, 100.0f) == 0.0f);

    /* Latched until reset, even after current returns to normal. */
    in = sample(0.0f, 0.0f, 203u, t += 100u);
    assert(ecu_char_limiter_update(&l, &in));

    /* Overcurrent trip at the fixed 50 A limit, sign ignored (regen side). */
    ecu_char_limiter_init(&l);
    in = sample(-50.5f, 20.0f, 1u, 100u);
    assert(ecu_char_limiter_update(&l, &in));
    assert(l.fault_reason == ECU_CHAR_FAULT_OVERCURRENT);

    /* Exactly at the limit does not trip (strictly greater). */
    ecu_char_limiter_init(&l);
    in = sample(50.0f, 20.0f, 1u, 100u);
    assert(!ecu_char_limiter_update(&l, &in));

    /* Stale measurement with torque active: trip. */
    ecu_char_limiter_init(&l);
    in = sample(10.0f, 20.0f, 1u, 100u);
    in.now_ms = 100u + ECU_CHAR_MAX_MEASUREMENT_AGE_MS + 1u;
    assert(ecu_char_limiter_update(&l, &in));
    assert(l.fault_reason == ECU_CHAR_FAULT_MEASUREMENT_LOST);

    /* Stale measurement at zero torque: no trip, but no torque either. */
    ecu_char_limiter_init(&l);
    in = sample(10.0f, 0.0f, 1u, 100u);
    in.measurement_valid = false;
    assert(!ecu_char_limiter_update(&l, &in));
    assert(l.torque_limit_nm == 0.0f);

    /* Selection preconditions. */
    ecu_char_limiter_init(&l);
    l.torque_limit_nm = 80.0f;
    assert(sel(&l, 60.0f) == 60.0f);
    assert(sel(&l, 120.0f) == 80.0f);
    assert(sel(&l, -30.0f) == 0.0f);   /* motoring only */
    assert(ecu_char_select_torque(&l, 60.0f, CEIL, 220.0f, false, true, 200.0f, true) == 0.0f);
    assert(ecu_char_select_torque(&l, 60.0f, CEIL, 220.0f, true, false, 200.0f, true) == 0.0f);
    assert(ecu_char_select_torque(&l, 60.0f, CEIL, 220.0f, true, true, 0.0f, true) == 0.0f);
    assert(ecu_char_select_torque(&l, 60.0f, CEIL, 220.0f, true, true, NAN, true) == 0.0f);
    assert(ecu_char_select_torque(&l, 60.0f, CEIL, 220.0f, true, true, 200.0f, false) == 0.0f);
    assert(ecu_char_select_torque(&l, 60.0f, CEIL, 40.0f, true, true, 200.0f, true) == 40.0f);
    l.torque_limit_nm = 200.0f;
    assert(sel(&l, 300.0f) == CEIL);

    /* Non-finite current is treated as lost measurement. */
    ecu_char_limiter_init(&l);
    in = sample(NAN, 20.0f, 1u, 100u);
    assert(ecu_char_limiter_update(&l, &in));

    puts("PASS characterization limiter");
    return 0;
}
