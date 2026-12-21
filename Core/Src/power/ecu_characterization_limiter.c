/* See ecu_characterization_limiter.h. Characterization builds only. */
#include "power/ecu_characterization_limiter.h"

#include <math.h>
#include <string.h>

static void latch(ecu_char_limiter_t *lim, ecu_char_fault_t reason)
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
        latch(lim, ECU_CHAR_FAULT_INPUT_INVALID);
        return true;
    }
    if(lim->fault_latched)
    {
        lim->torque_limit_nm = 0.0f;
        return true;
    }

    const bool torque_active = (in->committed_torque_nm != 0.0f);
    const uint32_t age_ms = (uint32_t)(in->now_ms - in->sample_tick_ms);
    const bool fresh = in->measurement_valid &&
        isfinite(in->measured_pack_current_a) &&
        (age_ms <= ECU_CHAR_MAX_MEASUREMENT_AGE_MS);

    if(!fresh)
    {
        /* Without a trustworthy measurement the limiter is blind. With torque
         * active that is a trip; at zero torque it only withholds torque. */
        if(torque_active)
        {
            latch(lim, ECU_CHAR_FAULT_MEASUREMENT_LOST);
            return true;
        }
        lim->torque_limit_nm = 0.0f;
        return false;
    }

    /* Act once per physical sample, not once per task cycle. */
    if(lim->sample_seen && (in->sample_sequence == lim->last_sequence))
    {
        return false;
    }
    lim->sample_seen = true;
    lim->last_sequence = in->sample_sequence;
    lim->last_sample_tick_ms = in->sample_tick_ms;

    const float magnitude_a = fabsf(in->measured_pack_current_a);
    lim->last_measured_a = in->measured_pack_current_a;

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

    if(magnitude_a > trip_a)
    {
        if(lim->over_limit_count < UINT16_MAX)
        {
            lim->over_limit_count++;
        }
        lim->torque_limit_nm = 0.0f;
        if(lim->over_limit_count >= ECU_CHAR_TRIP_SAMPLES)
        {
            latch(lim, ECU_CHAR_FAULT_OVERCURRENT);
            return true;
        }
        return false;
    }
    lim->over_limit_count = 0u;

    float limit = lim->torque_limit_nm;
    if(magnitude_a > (ECU_CHAR_BACKOFF_FRACTION * trip_a))
    {
        limit -= ECU_CHAR_LIMIT_STEP_DOWN_NM;
        if(lim->backoff_count != UINT32_MAX)
        {
            lim->backoff_count++;
        }
    }
    else
    {
        limit += ECU_CHAR_LIMIT_STEP_UP_NM;
        const float windup_cap =
            fabsf(in->committed_torque_nm) + ECU_CHAR_LIMIT_HEADROOM_NM;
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
    return floorf(t * 10.0f) / 10.0f;
}
