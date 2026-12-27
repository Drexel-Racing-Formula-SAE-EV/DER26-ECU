/* Host tests for the wheels-up characterization limiter. Author: Mahad Faisal* (2026) */
#include <assert.h>
#include <math.h>
#include <stdio.h>

#include "logic/torque/ecu_characterization_limiter.h"

#define CEIL 150.0f
#define ILIM 50.0f

static ecu_char_monitor_input_t sample(float amps, float committed_nm,
                                       uint32_t seq, uint32_t now)
{
    ecu_char_monitor_input_t in = {
        .measured_pack_current_a = amps,
        .dcl_a = 200.0f,
        .committed_torque_nm = committed_nm,
        .torque_feedback_nm = committed_nm,
        .motor_speed_rpm = 100.0f,          /* slow: the ceiling is the only limit */
        .bus_voltage_v = 220.0f,
        .operating_point_valid = true,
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

    l.torque_limit_nm = nextafterf(14.8f, 0.0f);
    assert(sel(&l, 100.0f) == 14.7f);
    l.torque_limit_nm = 14.8f;
    assert(sel(&l, 100.0f) == 14.8f);
    ecu_char_limiter_init(&l);

    /* The limit rises to the 150 Nm ceiling. */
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

    /* Below the limit nothing is taken back. */
    in = sample(45.0f, committed, 201u, t += 100u);
    assert(!ecu_char_limiter_update(&l, &in));
    assert((l.torque_limit_nm == before) && (l.backoff_count == 0u));

    /* 60 A that the commands do not explain: 500 Nm/s from the torque applied,
     * and a trip after 300 ms over the limit. */
    const float start_nm = committed;
    for(uint32_t k = 1u; k <= 3u; k++)
    {
        in = sample(60.0f, committed, 201u + k, t += 100u);
        assert(ecu_char_limiter_update(&l, &in) == (k == 3u));
        if(k == 1u) assert(fabsf(l.torque_limit_nm - (start_nm - 50.0f)) < 0.01f);
        committed = sel(&l, 100.0f);
    }
    assert(l.fault_reason == ECU_CHAR_FAULT_OVERCURRENT);
    assert(sel(&l, 100.0f) == 0.0f);

    /* Latched until reset, even after current returns to normal. */
    in = sample(0.0f, 0.0f, 205u, t += 100u);
    assert(ecu_char_limiter_update(&l, &in));

    /* The cut holds ECU_CHAR_TRIP_CLEAR_MS from the trip even if the current is
     * gone on the very next cycle. */
    ecu_char_limiter_init(&l);
    for(uint32_t seq = 1u; seq <= 3u; seq++)
    {
        in = sample(60.0f, 20.0f, seq, 600000u + seq * 100u);
        assert(ecu_char_limiter_update(&l, &in) == (seq == 3u));
    }
    for(uint32_t ms = 10u; ms <= ECU_CHAR_TRIP_CLEAR_MS; ms += 10u)
    {
        in = sample(0.0f, 0.0f, 3u + ms / 100u, 600300u + ms);
        assert(ecu_char_limiter_update(&l, &in) == (ms < ECU_CHAR_TRIP_CLEAR_MS));
    }

    /* It does not clear while 0x68C still shows the current, or while the
     * current is still above a DCL lower than the fixed limit. */
    for(uint32_t fast = 0u; fast <= 1u; fast++)
    {
        ecu_char_limiter_init(&l);
        for(uint32_t k = 1u; k <= 40u; k++)
        {
            in = sample((k <= 3u) ? 60.0f : (fast ? 0.0f : 38.0f),
                        (k <= 3u) ? 20.0f : 0.0f, k, 1000u + k * 100u);
            in.dcl_a = fast ? 200.0f : 35.0f;
            in.fast_valid = fast != 0u; in.fast_current_a = 60.0f;
            in.fast_sequence = k; in.fast_tick_ms = in.now_ms;
            const bool cut = ecu_char_limiter_update(&l, &in);
            assert(cut || (k < 3u));
        }
    }

    /* Overcurrent trip at the fixed 50 A limit, sign ignored (regen side). */
    ecu_char_limiter_init(&l);
    in = sample(-50.5f, 20.0f, 1u, 100u);
    assert(!ecu_char_limiter_update(&l, &in));
    in.sample_sequence = 2u; assert(!ecu_char_limiter_update(&l, &in));
    in.sample_sequence = 3u; assert(ecu_char_limiter_update(&l, &in));
    assert(l.fault_reason == ECU_CHAR_FAULT_OVERCURRENT);

    /* Exactly at the limit does not trip (strictly greater). */
    ecu_char_limiter_init(&l);
    in = sample(50.0f, 20.0f, 1u, 100u);
    assert(!ecu_char_limiter_update(&l, &in));

    /* Stale measurement with torque active: zero torque, counted once, no
     * latch. Torque ramps up from zero when data returns. */
    ecu_char_limiter_init(&l);
    in = sample(10.0f, 20.0f, 1u, 100u);
    assert(!ecu_char_limiter_update(&l, &in) && (l.torque_limit_nm > 0.0f));
    in.now_ms = 100u + ECU_CHAR_MAX_MEASUREMENT_AGE_MS + 1u;
    assert(!ecu_char_limiter_update(&l, &in) && !ecu_char_limiter_update(&l, &in));
    /* For ECU_CHAR_RESUME_MS only the selection is zero; then the ramp restarts. */
    assert((l.torque_limit_nm > 0.0f) && (l.lost_count == 1u) && !l.fault_latched);
    assert(ecu_char_select_torque(&l, 60.0f, CEIL, 220.0f, true, true, 200.0f, false) == 0.0f);
    in.committed_torque_nm = 0.0f; in.now_ms += ECU_CHAR_RESUME_MS + 1u;
    assert(!ecu_char_limiter_update(&l, &in) && (l.torque_limit_nm == 0.0f));
    in = sample(10.0f, 0.0f, 2u, 2000u);
    assert(!ecu_char_limiter_update(&l, &in));
    assert((l.torque_limit_nm > 0.0f) && (l.torque_limit_nm <= 10.01f));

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
    assert(!ecu_char_limiter_update(&l, &in) && (l.lost_count == 1u));

    /* ---- 0x68C fast current ---- */
    /* 500 Nm/s: 100 Nm after 0.2 s, the ceiling after 0.3 s. */
    ecu_char_limiter_init(&l);
    committed = 0.0f;
    for(uint32_t k = 0u; k <= 15u; k++)
    {
        in = sample(10.0f, committed, 1u + (k / 5u), 1000u + (k / 5u) * 100u);
        in.now_ms = 1000u + k * 20u;
        in.fast_current_a = 10.0f; in.fast_sequence = k + 1u;
        in.fast_tick_ms = in.now_ms; in.fast_valid = true;
        assert(!ecu_char_limiter_update(&l, &in));
        committed = sel(&l, 200.0f);
        if(k == 10u) assert((committed > 95.0f) && (committed < 115.0f));
    }
    assert(l.using_fast && (committed == CEIL));

    /* Each sample over the limit backs off 10 Nm, the fifteenth trips. */
    ecu_char_limiter_init(&l);
    l.torque_limit_nm = 108.0f;
    in = sample(30.0f, 100.0f, 1u, 1000u);
    in.fast_valid = true; in.fast_current_a = 60.0f;
    for(uint32_t k = 1u; k <= 15u; k++)
    {
        in.sample_tick_ms = 1000u + k * 20u; in.fast_sequence = k; in.now_ms = in.fast_tick_ms = 1000u + k * 20u;
        const bool tripped = ecu_char_limiter_update(&l, &in);
        assert(tripped == (k == 15u));
        if(k == 1u) assert(fabsf(l.torque_limit_nm - 90.0f) < 0.01f);
        if(k == 11u) assert(l.torque_limit_nm == 0.0f);  /* torque gone well before the trip */
        in.committed_torque_nm = sel(&l, 100.0f);
    }
    assert(l.fault_reason == ECU_CHAR_FAULT_OVERCURRENT);

    /* One good sample restarts the count; a repeated sequence adds nothing. */
    ecu_char_limiter_init(&l);
    in = sample(30.0f, 50.0f, 1u, 1000u);
    in.fast_valid = true;
    for(uint32_t k = 1u; k <= 40u; k++)
    {
        in.fast_current_a = ((k % 5u) == 0u) ? 20.0f : 60.0f;
        in.fast_sequence = k; in.sample_sequence = k;
        in.now_ms = in.fast_tick_ms = in.sample_tick_ms = 1000u + k * 20u;
        assert(!ecu_char_limiter_update(&l, &in));
        assert(!ecu_char_limiter_update(&l, &in));
    }

    /* Three averages over the limit trip even if every fast sample is low. */
    ecu_char_limiter_init(&l);
    in = sample(60.0f, 20.0f, 1u, 1000u);
    in.fast_valid = true; in.fast_current_a = 10.0f;
    in.fast_sequence = 1u; in.fast_tick_ms = 1000u;
    assert(!ecu_char_limiter_update(&l, &in));
    in.sample_sequence = 2u; assert(!ecu_char_limiter_update(&l, &in));
    in.sample_sequence = 3u; assert(ecu_char_limiter_update(&l, &in));

    /* Either message alone is enough; losing both cuts torque. */
    ecu_char_limiter_init(&l);
    in = sample(10.0f, 20.0f, 1u, 1000u);
    in.fast_valid = true; in.fast_current_a = 10.0f;
    in.fast_sequence = 1u; in.fast_tick_ms = 1290u; in.now_ms = 1300u;
    assert(!ecu_char_limiter_update(&l, &in) && l.using_fast);
    in.sample_tick_ms = 1300u; in.sample_sequence = 2u; in.now_ms = 1391u;
    assert(!ecu_char_limiter_update(&l, &in) && !l.using_fast);
    in.now_ms = 1701u;
    assert(!ecu_char_limiter_update(&l, &in));
    assert(l.lost_count == 1u);

    /* A 100 ms cut resumes at the earlier limit, a 600 ms cut ramps from zero. */
    for(uint32_t cut = 100u; cut <= 600u; cut += 500u)
    {
        ecu_char_limiter_init(&l);
        uint32_t seq = 1u, now = 1000u;
        float nm = 0.0f;
        for(; now < 7000u; now += 20u, seq++)
        {
            in = sample(10.0f, nm, 1u + now / 100u, now);
            in.fast_valid = true; in.fast_current_a = 10.0f; in.fast_sequence = seq; in.fast_tick_ms = now;
            assert(!ecu_char_limiter_update(&l, &in));
            nm = sel(&l, 80.0f);
        }
        assert(nm == 80.0f);
        for(const uint32_t end = now + cut; now <= end; now += 20u, seq++)
        {
            in = sample(5.0f, 0.0f, 1u + now / 100u, now);
            in.fast_valid = true; in.fast_current_a = 5.0f; in.fast_sequence = seq; in.fast_tick_ms = now;
            assert(!ecu_char_limiter_update(&l, &in));
        }
        assert((cut == 100u) ? (sel(&l, 80.0f) == 80.0f) : (sel(&l, 80.0f) <= 11.0f));
    }

    /* ---- speed and voltage ---- */
    /* 3000 rpm, 220 V, real gain 0.90, current 100 ms late: torque starts at the
     * safe estimate, never passes the limit, and settles at 95 % of it. */
    ecu_char_limiter_init(&l);
    float nm = 0.0f, amps_line[5] = {0}, peak = 0.0f, amps = 0.0f;
    const float per_nm = 3000.0f * 0.10472f / 0.90f / 220.0f;
    for(uint32_t k = 0u; k < 200u; k++)
    {
        in = sample(0.0f, nm, 1u + (k / 5u), 1000u + (k / 5u) * 100u);
        in.motor_speed_rpm = 3000.0f;
        in.now_ms = in.fast_tick_ms = 1000u + k * 20u;
        in.fast_valid = true; in.fast_sequence = k + 1u;
        in.fast_current_a = amps_line[k % 5u];
        amps_line[k % 5u] = nm * per_nm;
        assert(!ecu_char_limiter_update(&l, &in));
        nm = sel(&l, 150.0f);
        amps = nm * per_nm;
        if(amps > peak) peak = amps;
        if(k == 5u) assert(fabsf(amps - ILIM * 0.95f * ECU_CHAR_GAIN_START / 0.90f) < 0.6f);
    }
    assert((amps > 0.94f * ILIM) && (peak < 0.97f * ILIM) && (fabsf(l.gain - 0.90f) < 0.01f));

    /* Twice the speed or a lower AMS limit takes torque off on the next cycle, with
     * no new current sample, and neither counts as an over-current. */
    const float at_speed = l.torque_limit_nm;
    in.now_ms += 10u; in.motor_speed_rpm = 6000.0f;
    assert(!ecu_char_limiter_update(&l, &in) && (l.torque_limit_nm < 0.5f * at_speed));
    in.motor_speed_rpm = 3000.0f; in.now_ms += 10u;
    in.dcl_a = 20.0f; in.fast_sequence++; in.fast_current_a = amps; in.fast_tick_ms = in.now_ms;
    assert(!ecu_char_limiter_update(&l, &in) && (l.torque_limit_nm < 0.4f * at_speed));
    assert(l.over_limit_ms == 0u);

    /* No speed or no voltage: no torque. */
    for(uint32_t k = 0u; k < 3u; k++)
    {
        l.torque_limit_nm = 80.0f;
        in = sample(10.0f, 80.0f, 900u + k, 90000u + k * 100u);
        if(k == 0u) in.operating_point_valid = false;
        if(k == 1u) in.bus_voltage_v = 0.0f;
        if(k == 2u) in.motor_speed_rpm = NAN;
        assert(!ecu_char_limiter_update(&l, &in) && (l.torque_limit_nm == 0.0f));
    }

    puts("PASS characterization limiter");
    return 0;
}
