/* See ecu_characterization_limiter.h. Characterization builds only. */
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
    if(lim->fault_latched)
    {
        const float eff_a = ecu_char_effective_limit_a(in->current_limit_a, in->dcl_a);
        const float allowed_a = ECU_CHAR_BACKOFF_FRACTION *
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

    /* Hard trip uses the fixed limit AND the AMS DCL when authority is valid.
     * Lost authority is handled by torque selection (forced zero), not as an
     * overcurrent. */
    float trip_a = in->current_limit_a;
    if(in->authority_valid && in->discharge_authorized)
    {
        const float eff = ecu_char_effective_limit_a(in->current_limit_a,
                                                     in->dcl_a);
        if(eff > 0.0f)
        {
            trip_a = eff;
        }
    }

    /* Act once per physical sample, not once per task cycle. */
    const bool new_slow = slow_fresh &&
        (!lim->sample_seen || (in->sample_sequence != lim->last_sequence));
    const bool new_fast = fast_fresh &&
        (!lim->fast_seen || (in->fast_sequence != lim->last_fast_sequence));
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
    if(fast_fresh ? !new_fast : !new_slow)
    {
        return false;
    }

    const float current_a = fast_fresh ? in->fast_current_a :
                                         in->measured_pack_current_a;
    const uint32_t period_ms = fast_fresh ? ECU_CHAR_FAST_PERIOD_MS :
                                            ECU_CHAR_SLOW_PERIOD_MS;
    const float period_s = (float)period_ms * 0.001f;
    const float magnitude_a = fabsf(current_a);
    lim->last_measured_a = current_a;
    lim->last_sample_tick_ms = fast_fresh ? in->fast_tick_ms : in->sample_tick_ms;

    float limit = lim->torque_limit_nm;
    if(magnitude_a > trip_a)
    {
        lim->over_limit_ms += period_ms;
        if(lim->over_limit_ms >= ECU_CHAR_TRIP_TIME_MS)
        {
            latch(lim, ECU_CHAR_FAULT_OVERCURRENT, in->now_ms);
            return true;
        }
        /* Start from the torque being applied, not the headroom above it. */
        const float committed = fabsf(in->committed_torque_nm);
        limit = ((limit < committed) ? limit : committed) -
                (ECU_CHAR_LIMIT_RATE_OVER_NM_S * period_s);
        if(lim->backoff_count != UINT32_MAX)
        {
            lim->backoff_count++;
        }
    }
    else if(magnitude_a > (ECU_CHAR_BACKOFF_FRACTION * trip_a))
    {
        lim->over_limit_ms = 0u;
        limit -= ECU_CHAR_LIMIT_RATE_DOWN_NM_S * period_s;
        if(lim->backoff_count != UINT32_MAX)
        {
            lim->backoff_count++;
        }
    }
    else
    {
        lim->over_limit_ms = 0u;
        limit += ECU_CHAR_LIMIT_RATE_UP_NM_S * period_s;
        const float windup_cap =
            lim->last_torque_nm + ECU_CHAR_LIMIT_HEADROOM_NM;
        if(limit > windup_cap)
        {
            limit = windup_cap;
        }
    }
    if(limit < 0.0f)
    {
        limit = 0.0f;
    }
    if(limit > in->ceiling_nm)
    {
        limit = in->ceiling_nm;
    }
    lim->torque_limit_nm = limit;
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
    /* Quantize down to the 0.1 Nm command resolution. */
    const float steps = floorf(t * 10.0f);
    const float quantized = steps / 10.0f;
    /* Multiplication can round up to the next command step. */
    return (quantized <= t) ? quantized : (steps - 1.0f) / 10.0f;
}
