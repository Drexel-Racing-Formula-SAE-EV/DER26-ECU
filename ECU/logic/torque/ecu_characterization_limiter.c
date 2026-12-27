/* See ecu_characterization_limiter.h. ECU_MEASURED_CURRENT_LIMITER builds only.
 * Author: Mahad Faisal* (2026) */
#include "logic/torque/ecu_characterization_limiter.h"

#include <math.h>
#include <string.h>

static void latch(ecu_char_limiter_t *lim, ecu_char_fault_t reason, uint32_t now_ms)
{
    if(!lim->fault_latched)
    {
        lim->fault_reason = reason;
        if(lim->trip_count != UINT32_MAX)
        {
            lim->trip_count++;
        }
    }
    lim->fault_latched = true;
    lim->fault_tick_ms = now_ms;
    lim->torque_limit_nm = 0.0f;
}

void ecu_char_limiter_init(ecu_char_limiter_t *lim)
{
    if(lim == NULL)
    {
        return;
    }
    memset(lim, 0, sizeof(*lim));
    lim->fault_reason = ECU_CHAR_FAULT_NONE;
    lim->gain = ECU_CHAR_GAIN_START;
}

float ecu_char_effective_limit_a(float current_limit_a, float dcl_a)
{
    if(!isfinite(current_limit_a) || !isfinite(dcl_a) ||
       (current_limit_a <= 0.0f) || (dcl_a <= 0.0f))
    {
        return 0.0f;
    }
    return (dcl_a < current_limit_a) ? dcl_a : current_limit_a;
}

static float at_most(float value, float limit)
{
    return (value < limit) ? value : limit;
}

static float at_least(float value, float limit)
{
    return (value > limit) ? value : limit;
}

/* Remember the command and the speed / voltage of this cycle. */
static void note_history(ecu_char_limiter_t *lim, const ecu_char_monitor_input_t *in,
                         float limit_a)
{
    const float speed = fabsf(in->motor_speed_rpm) * 0.10472f;
    const float ratio = speed / in->bus_voltage_v;
    const float command = fabsf(in->committed_torque_nm);
    const float feedback = isfinite(in->torque_feedback_nm) ? fabsf(in->torque_feedback_nm) : 0.0f;
    const float torque_low = at_most(command, feedback);
    const float torque_high = at_least(command, feedback);
    const uint32_t slot = in->now_ms / ECU_CHAR_HISTORY_SLOT_MS;
    const uint32_t age_ms = in->now_ms - lim->last_update_ms;

    if(!lim->history_seen)
    {
        lim->speed_rate_rad_s2 = 0.0f;
    }
    else if(age_ms > 0u)
    {
        const float rate = (speed - lim->speed_rad_s) * 1000.0f / (float)age_ms;
        lim->speed_rate_rad_s2 += 0.5f * (rate - lim->speed_rate_rad_s2);
    }
    lim->speed_rad_s = speed;

    const uint32_t behind = lim->history_seen ? (slot - lim->history_slot) : ECU_CHAR_HISTORY_SLOTS;
    const ecu_char_slot_t now = {torque_low, torque_high, ratio, ratio, limit_a};
    ecu_char_slot_t fill = lim->history[lim->history_slot % ECU_CHAR_HISTORY_SLOTS];
    if(!lim->history_seen || (behind >= ECU_CHAR_HISTORY_SLOTS))
    {
        fill = now;
        /* No history: nothing before this call can explain a current. */
        fill.torque_min_nm = 0.0f;
    }
    for(uint32_t i = (behind < ECU_CHAR_HISTORY_SLOTS) ? behind : ECU_CHAR_HISTORY_SLOTS; i > 0u; i--)
    {
        lim->history[(slot - i + 1u) % ECU_CHAR_HISTORY_SLOTS] = fill;
    }
    ecu_char_slot_t *s = &lim->history[slot % ECU_CHAR_HISTORY_SLOTS];
    if(behind == 1u)
    {
        *s = now;
    }
    s->torque_min_nm = at_most(s->torque_min_nm, torque_low);
    s->torque_max_nm = at_least(s->torque_max_nm, torque_high);
    s->ratio_min = at_most(s->ratio_min, ratio);
    s->ratio_max = at_least(s->ratio_max, ratio);
    s->limit_max_a = at_least(s->limit_max_a, limit_a);
    lim->history_slot = slot;
    lim->history_seen = true;
}

/* Correct the gain with one current sample. Returns true when the current is
 * higher than any recent command explains. */
static bool learn_gain(ecu_char_limiter_t *lim, float magnitude_a, float limit_a,
                       uint32_t window)
{
    ecu_char_slot_t all = lim->history[lim->history_slot % ECU_CHAR_HISTORY_SLOTS];
    for(uint32_t i = 1u; i < window; i++)
    {
        const ecu_char_slot_t *s = &lim->history[(lim->history_slot - i) % ECU_CHAR_HISTORY_SLOTS];
        all.torque_min_nm = at_most(all.torque_min_nm, s->torque_min_nm);
        all.torque_max_nm = at_least(all.torque_max_nm, s->torque_max_nm);
        all.ratio_min = at_most(all.ratio_min, s->ratio_min);
        all.ratio_max = at_least(all.ratio_max, s->ratio_max);
    }
    /* Pack current at a gain of 1, for the weakest and strongest recent point. */
    const float least_a = all.torque_min_nm * all.ratio_min;
    const float most_a = all.torque_max_nm * all.ratio_max;
    const bool unexplained = magnitude_a > ((1.1f * most_a / lim->gain) + 3.0f);

    if(magnitude_a >= (ECU_CHAR_GAIN_MIN_LOAD * limit_a))
    {
        float gain = lim->gain;
        if((gain * magnitude_a) < least_a)
        {
            gain = least_a / magnitude_a;
        }
        else if((gain * magnitude_a) > most_a)
        {
            gain = most_a / magnitude_a;
        }
        lim->gain += ECU_CHAR_GAIN_STEP * (gain - lim->gain);
        lim->gain = at_most(at_least(lim->gain, ECU_CHAR_GAIN_MIN), ECU_CHAR_GAIN_MAX);
    }
    return unexplained;
}

bool ecu_char_limiter_update(ecu_char_limiter_t *lim,
                             const ecu_char_monitor_input_t *in)
{
    if(lim == NULL)
    {
        return true;
    }
    if(in == NULL || !isfinite(in->ceiling_nm) || (in->ceiling_nm < 0.0f) ||
       !isfinite(in->committed_torque_nm))
    {
        latch(lim, ECU_CHAR_FAULT_INPUT_INVALID, in ? in->now_ms : 0u);
        return true;
    }
    const uint32_t cycle_ms = in->now_ms - lim->last_update_ms;
    const bool point_valid = in->operating_point_valid &&
        isfinite(in->motor_speed_rpm) && isfinite(in->bus_voltage_v) &&
        (in->bus_voltage_v > 1.0f);
    /* The fixed limit AND the AMS DCL when authority is valid.
     * Lost authority is handled by torque selection (forced zero), not as an
     * overcurrent. */
    float limit_a = in->current_limit_a;
    if(in->authority_valid && in->discharge_authorized)
    {
        const float eff = ecu_char_effective_limit_a(in->current_limit_a,
                                                     in->dcl_a);
        if(eff > 0.0f)
        {
            limit_a = eff;
        }
    }

    if(point_valid)
    {
        note_history(lim, in, limit_a);
    }
    else
    {
        lim->history_seen = false;
    }
    lim->last_update_ms = in->now_ms;
    if(lim->fault_latched)
    {
        const float eff_a = ecu_char_effective_limit_a(in->current_limit_a, in->dcl_a);
        const float allowed_a = ECU_CHAR_CLEAR_FRACTION *
            ((in->authority_valid && in->discharge_authorized && (eff_a > 0.0f)) ? eff_a : in->current_limit_a);
        const bool fast_high = in->fast_valid &&
            ((uint32_t)(in->now_ms - in->fast_tick_ms) <= ECU_CHAR_MAX_FAST_AGE_MS) &&
            !(fabsf(in->fast_current_a) < allowed_a);
        const bool quiet = (in->committed_torque_nm == 0.0f) && in->measurement_valid &&
            ((uint32_t)(in->now_ms - in->sample_tick_ms) <= ECU_CHAR_MAX_MEASUREMENT_AGE_MS) &&
            (fabsf(in->measured_pack_current_a) < allowed_a) && !fast_high;
        lim->torque_limit_nm = 0.0f;
        if((lim->fault_reason != ECU_CHAR_FAULT_OVERCURRENT) || !quiet)
        {
            lim->fault_tick_ms = in->now_ms;
            return true;
        }
        if((uint32_t)(in->now_ms - lim->fault_tick_ms) < ECU_CHAR_TRIP_CLEAR_MS)
        {
            return true;
        }
        lim->fault_latched = false;
        lim->over_limit_ms = 0u;
        lim->slow_over_limit_ms = 0u;
        lim->last_torque_nm = 0.0f;
    }

    const bool torque_active = (in->committed_torque_nm != 0.0f);
    /* Highest torque applied in the last ECU_CHAR_RESUME_MS. */
    if((fabsf(in->committed_torque_nm) >= lim->last_torque_nm) ||
       ((uint32_t)(in->now_ms - lim->last_torque_ms) > ECU_CHAR_RESUME_MS))
    {
        lim->last_torque_nm = fabsf(in->committed_torque_nm);
        lim->last_torque_ms = in->now_ms;
    }
    const bool short_cut = (lim->last_torque_nm > 0.0f);
    const bool slow_fresh = in->measurement_valid &&
        isfinite(in->measured_pack_current_a) &&
        ((uint32_t)(in->now_ms - in->sample_tick_ms) <=
         ECU_CHAR_MAX_MEASUREMENT_AGE_MS);
    const bool fast_fresh = in->fast_valid && isfinite(in->fast_current_a) &&
        ((uint32_t)(in->now_ms - in->fast_tick_ms) <= ECU_CHAR_MAX_FAST_AGE_MS);

    if(!slow_fresh && !fast_fresh)
    {
        /* Blind: no torque until data returns, then ramp up from zero. */
        if(torque_active && !lim->data_lost)
        {
            lim->data_lost = true;
            if(lim->lost_count != UINT32_MAX)
            {
                lim->lost_count++;
            }
        }
        /* Torque selection already returns zero without fresh data. */
        if(!short_cut)
        {
            lim->torque_limit_nm = 0.0f;
        }
        lim->over_limit_ms = 0u;
        lim->slow_over_limit_ms = 0u;
        return false;
    }

    lim->data_lost = false;

    /* Act once per physical sample, not once per task cycle. */
    const bool new_slow = slow_fresh &&
        (!lim->sample_seen || (in->sample_sequence != lim->last_sequence));
    const bool new_fast = fast_fresh &&
        (!lim->fast_seen || (in->fast_sequence != lim->last_fast_sequence));
    /* See ECU_CHAR_TRIP_TIME_MS. */
    float trip_a = limit_a;
    for(uint32_t i = 0u; point_valid && (i < ECU_CHAR_FAST_WINDOW_SLOTS); i++)
    {
        trip_a = at_least(trip_a,
            lim->history[(lim->history_slot - i) % ECU_CHAR_HISTORY_SLOTS].limit_max_a);
    }
    if(new_slow)
    {
        lim->sample_seen = true;
        lim->last_sequence = in->sample_sequence;
        /* The averages are checked whichever message steers the torque limit. */
        lim->slow_over_limit_ms = (fabsf(in->measured_pack_current_a) > trip_a) ?
            (lim->slow_over_limit_ms + ECU_CHAR_SLOW_PERIOD_MS) : 0u;
        if(lim->slow_over_limit_ms >= ECU_CHAR_TRIP_TIME_MS)
        {
            lim->last_measured_a = in->measured_pack_current_a;
            lim->last_sample_tick_ms = in->sample_tick_ms;
            lim->over_limit_ms = ECU_CHAR_TRIP_TIME_MS;
            latch(lim, ECU_CHAR_FAULT_OVERCURRENT, in->now_ms);
            return true;
        }
    }
    if(new_fast)
    {
        lim->fast_seen = true;
        lim->last_fast_sequence = in->fast_sequence;
    }
    lim->using_fast = fast_fresh;
    bool cut = false;
    if(fast_fresh ? new_fast : new_slow)
    {
        const float current_a = fast_fresh ? in->fast_current_a :
                                             in->measured_pack_current_a;
        const uint32_t period_ms = fast_fresh ? ECU_CHAR_FAST_PERIOD_MS :
                                                ECU_CHAR_SLOW_PERIOD_MS;
        const float magnitude_a = fabsf(current_a);
        lim->last_measured_a = current_a;
        lim->last_sample_tick_ms = fast_fresh ? in->fast_tick_ms : in->sample_tick_ms;

        const bool unexplained = !point_valid ||
            learn_gain(lim, magnitude_a, limit_a, fast_fresh ?
                       ECU_CHAR_FAST_WINDOW_SLOTS : ECU_CHAR_SLOW_WINDOW_SLOTS);
        lim->over_limit_ms = (magnitude_a > trip_a) ?
            (lim->over_limit_ms + period_ms) : 0u;
        if(lim->over_limit_ms >= ECU_CHAR_TRIP_TIME_MS)
        {
            latch(lim, ECU_CHAR_FAULT_OVERCURRENT, in->now_ms);
            return true;
        }
        cut = (magnitude_a > limit_a) && unexplained;
        if(cut)
        {
            /* Start from the torque being applied, not from the limit above it. */
            lim->torque_limit_nm =
                at_most(lim->torque_limit_nm, fabsf(in->committed_torque_nm)) -
                (ECU_CHAR_LIMIT_RATE_OVER_NM_S * (float)period_ms * 0.001f);
            if(lim->backoff_count != UINT32_MAX)
            {
                lim->backoff_count++;
            }
        }
    }

    float limit = lim->torque_limit_nm;
    const bool over = fabsf(lim->last_measured_a) > limit_a;
    if(!cut && !over)
    {
        /* A late cycle does not rise more than a normal one. */
        const uint32_t rise_ms = (cycle_ms < ECU_CHAR_FAST_PERIOD_MS) ? cycle_ms : ECU_CHAR_FAST_PERIOD_MS;
        limit += ECU_CHAR_LIMIT_RATE_UP_NM_S * (float)rise_ms * 0.001f;
    }
    if(!short_cut)
    {
        limit = at_most(limit, ECU_CHAR_LIMIT_HEADROOM_NM);
    }
    /* Torque that draws the target current at the speed the motor will have. */
    float allowed_nm = 0.0f;
    if(point_valid)
    {
        const float speed = at_least(1.0f, lim->speed_rad_s +
            (ECU_CHAR_SPEED_LEAD_S * at_least(lim->speed_rate_rad_s2, 0.0f)));
        allowed_nm = lim->gain * limit_a *
                     (over ? ECU_CHAR_OVER_FRACTION : ECU_CHAR_TARGET_FRACTION) *
                     in->bus_voltage_v / speed;
    }
    lim->ceiling_current_a = limit_a;
    lim->predicted_ceiling_nm = allowed_nm;
    lim->torque_limit_nm = at_least(0.0f,
        at_most(limit, at_most(allowed_nm, in->ceiling_nm)));
    return false;
}

float ecu_char_select_torque(const ecu_char_limiter_t *lim,
                             float requested_nm,
                             float ceiling_nm,
                             float cm200_positive_cap_nm,
                             bool authority_valid,
                             bool discharge_authorized,
                             float dcl_a,
                             bool measurement_fresh)
{
    if((lim == NULL) || lim->fault_latched || !authority_valid ||
       !discharge_authorized || !measurement_fresh ||
       !isfinite(requested_nm) || !isfinite(ceiling_nm) ||
       !isfinite(cm200_positive_cap_nm) ||
       !isfinite(dcl_a) || (dcl_a <= 0.0f) ||
       (requested_nm <= 0.0f))
    {
        return 0.0f;    /* motoring only: negative requests become zero */
    }
    float t = requested_nm;
    if(t > ceiling_nm) t = ceiling_nm;
    if(t > cm200_positive_cap_nm) t = cm200_positive_cap_nm;
    if(t > lim->torque_limit_nm) t = lim->torque_limit_nm;
    if(t < 0.0f) t = 0.0f;
    return ecu_char_quantize_torque_down(t);
}

float ecu_char_quantize_torque_down(float torque_nm)
{
    const float steps = floorf(torque_nm * 10.0f);
    const float quantized = steps / 10.0f;
    /* Multiplication can round up to the next command step. */
    return (quantized <= torque_nm) ? quantized : (steps - 1.0f) / 10.0f;
}
