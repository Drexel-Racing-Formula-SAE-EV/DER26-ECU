/* ecu_pedal_event.c - see ecu_pedal_event.h. Author: Mahad Faisal* (2026) */
#include "logic/pedals/ecu_pedal_event.h"

bool ecu_pedal_event(const ecu_pedal_event_t *last, int percent,
                     bool torque_allowed, uint32_t elapsed_ms)
{
    /* Unlocking counts disable commands at the normal rate: only an active
     * torque command may be changed early. */
    if((last == 0) || !last->torque_active)
    {
        return false;
    }
    if(!torque_allowed)
    {
        return true; /* removing torque never waits */
    }
    if(last->was_event && (elapsed_ms < ECU_PEDAL_EVENT_SPACING_MS))
    {
        return false;
    }
    const int change = percent - last->commanded_percent;
    return (change >= ECU_PEDAL_EVENT_PERCENT) || (change <= -ECU_PEDAL_EVENT_PERCENT) ||
           ((percent == 0) && (last->commanded_percent != 0));
}

uint16_t ecu_pedal_slew_step(uint16_t step_per_10ms, uint32_t elapsed_ms)
{
    if(elapsed_ms >= 10u)
    {
        return step_per_10ms;
    }
    if(elapsed_ms == 0u)
    {
        elapsed_ms = 1u;
    }
    return (uint16_t)(((uint32_t)step_per_10ms * elapsed_ms) / 10u);
}
