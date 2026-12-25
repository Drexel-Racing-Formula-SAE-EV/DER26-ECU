/*
 * ecu_safety.c
 *
 * Pure ECU safety helpers used by production tasks and host SIL tests.
 */

#include <stddef.h>
#include <string.h>

#include "logic/faults/ecu_safety.h"
#include "config/ecu_config.h"

#define TO_LSB_U16(x) ((uint8_t)((x) & 0xFFu))
#define TO_MSB_U16(x) ((uint8_t)(((x) >> 8u) & 0xFFu))

bool ecu_faults_clear(const ecu_fault_inputs_t *faults)
{
    if(faults == NULL)
    {
        return false;
    }

    return !(faults->hard_fault ||
             faults->apps_fault ||
             faults->bse_fault ||
             faults->bppc_fault ||
             faults->ams_fault ||
             faults->canbus_fault ||
             faults->canbus_rx_fault ||
             faults->canbus_tx_fault ||
             faults->imd_fail ||
             faults->bms_fail ||
             faults->bspd_fail ||
             faults->cm200_fault);
}

bool ecu_rtd_conditions_met(const ecu_rtd_inputs_t *inputs)
{
    if(inputs == NULL)
    {
        return false;
    }

    return (inputs->tsal &&
            inputs->cascadia_ok &&
            inputs->brake_applied &&
            inputs->rtd_button &&
            ecu_faults_clear(&inputs->faults));
}

static bool ecu_rtd_buzz_conditions_met(const ecu_rtd_inputs_t *inputs)
{
    if(inputs == NULL)
    {
        return false;
    }

    /* The driver's dedicated action is momentary.  Brake actuation and all
     * safety conditions must remain present through the ready-to-drive sound,
     * but holding the button is not required. */
    return (inputs->tsal &&
            inputs->cascadia_ok &&
            inputs->brake_applied &&
            ecu_faults_clear(&inputs->faults));
}

ecu_rtd_step_t ecu_rtd_step(rtd_state_t state,
                            uint32_t buzz_start_tick,
                            const ecu_rtd_inputs_t *inputs,
                            uint32_t now_ms)
{
    ecu_rtd_step_t out = {
        .state = state,
        .buzz_start_tick = buzz_start_tick,
        .buzzer_on = false,
        .trip_pulse_requested = false,
    };

    if(inputs == NULL)
    {
        out.state = RTD_AWAIT_TSAL;
        return out;
    }

    switch(state)
    {
        case RTD_AWAIT_TSAL:
            if(inputs->tsal)
            {
                out.state = RTD_AWAIT_BUTTON_FALSE;
            }
            break;

        case RTD_AWAIT_BUTTON_FALSE:
            if(!inputs->tsal)
            {
                out.state = RTD_AWAIT_TSAL;
            }
            else if(!inputs->rtd_button)
            {
                out.state = RTD_AWAIT_CONDITIONS;
            }
            break;

        case RTD_AWAIT_CONDITIONS:
            if(!inputs->tsal)
            {
                out.state = RTD_AWAIT_TSAL;
            }
            else if(inputs->rtd_button && ecu_rtd_conditions_met(inputs))
            {
                out.state = RTD_BUZZING;
                out.buzz_start_tick = now_ms;
                out.buzzer_on = true;
            }
            else if(inputs->rtd_button)
            {
                /* A press made before brake/controller/safety conditions are
                 * valid is consumed.  Require release and a new deliberate
                 * action; do not arm later from a held button. */
                out.state = RTD_AWAIT_BUTTON_FALSE;
            }
            break;

        case RTD_BUZZING:
            if(!inputs->tsal)
            {
                out.state = RTD_AWAIT_TSAL;
            }
            else if(!ecu_rtd_buzz_conditions_met(inputs))
            {
                out.state = RTD_AWAIT_BUTTON_FALSE;
            }
            else if((uint32_t)(now_ms - buzz_start_tick) >= ECU_RTD_BUZZ_TIME_MS)
            {
                out.state = RTD_ENABLED;
            }
            else
            {
                out.state = RTD_BUZZING;
                out.buzzer_on = true;
            }
            break;

        case RTD_ENABLED:
            if(!inputs->tsal)
            {
                out.state = RTD_AWAIT_TSAL;
            }
            else if(!inputs->cascadia_ok || !ecu_faults_clear(&inputs->faults))
            {
                /* A new release/press cycle is required after every RTD loss;
                 * a held or stuck button cannot automatically re-enter RTD. */
                out.state = RTD_AWAIT_BUTTON_FALSE;
            }

            if(out.state != RTD_ENABLED)
            {
                out.trip_pulse_requested = true;
            }
            break;

        default:
            out.state = RTD_AWAIT_TSAL;
            break;
    }

    if(out.state != RTD_BUZZING)
    {
        out.buzzer_on = false;
    }

    return out;
}

bool ecu_torque_allowed(const ecu_torque_inputs_t *inputs)
{
    if(inputs == NULL)
    {
        return false;
    }

    return (inputs->cascadia_ok &&
            !inputs->hard_fault &&
            !inputs->apps_fault &&
            (inputs->rtd_mode == RTD_ENABLED) &&
            !inputs->bppc_fault &&
            !inputs->bse_fault &&
            !inputs->ams_fault &&
            !inputs->canbus_fault &&
            !inputs->canbus_rx_fault &&
            !inputs->canbus_tx_fault &&
            !inputs->imd_fail &&
            !inputs->bms_fail &&
            !inputs->bspd_fail &&
            !inputs->cm200_fault);
}

void ecu_discrete_filter_init(ecu_discrete_filter_t *filter)
{
    if(filter == NULL)
    {
        return;
    }

    filter->initialized = true;
    filter->faulted = true;
    filter->healthy_samples = 0u;
    filter->bad_samples = 0u;
}

bool ecu_discrete_fault_update(ecu_discrete_filter_t *filter,
                               bool raw_fault,
                               uint8_t assert_samples,
                               uint8_t clear_samples)
{
    if(filter == NULL)
    {
        return true;
    }

    if(!filter->initialized)
    {
        ecu_discrete_filter_init(filter);
    }

    if(raw_fault || (clear_samples == 0u))
    {
        filter->healthy_samples = 0u;
        if(filter->bad_samples < UINT8_MAX)
        {
            filter->bad_samples++;
        }
        if(filter->bad_samples >= assert_samples)
        {
            filter->faulted = true;
        }
        return filter->faulted;
    }
    filter->bad_samples = 0u;

    if(filter->healthy_samples < clear_samples)
    {
        filter->healthy_samples++;
    }

    if(filter->healthy_samples >= clear_samples)
    {
        filter->faulted = false;
    }

    return filter->faulted;
}

bool ecu_bspd_raw_is_fault(bool raw_pin_high)
{
#if ECU_BSPD_OK_ACTIVE_HIGH
    return !raw_pin_high;
#else
    return raw_pin_high;
#endif
}

void ecu_cm200_build_disable_packet(uint8_t data[ECU_CM200_DATALEN])
{
    if(data == NULL)
    {
        return;
    }

    memset(data, 0, ECU_CM200_DATALEN);
    /* Do not change direction during a disable transition; CM200 treats a
     * direction change while enabled as a lockout condition. */
    data[4] = ECU_CM200_FORWARD_DIRECTION;
    data[5] = 0u; /* Inverter enable bit = disabled. */
}

void ecu_cm200_build_torque_packet(uint8_t data[ECU_CM200_DATALEN], int16_t torque_cmd)
{
    uint16_t encoded;

    if(data == NULL)
    {
        return;
    }

    memset(data, 0, ECU_CM200_DATALEN);
    encoded = (uint16_t)torque_cmd;
    data[0] = TO_LSB_U16(encoded);
    data[1] = TO_MSB_U16(encoded);
    data[2] = 0u;
    data[3] = 0u;
    data[4] = ECU_CM200_FORWARD_DIRECTION;
    data[5] = 1u; /* Inverter Enable: 0-disable, 1-enable. */
    data[6] = 0u;
    data[7] = 0u;
}

void ecu_cm200_apply_rolling_counter(uint8_t data[ECU_CM200_DATALEN], uint8_t rolling_counter)
{
    if(data == NULL)
    {
        return;
    }

    data[5] = (uint8_t)((data[5] & ECU_CM200_CONTROL_MASK) |
                       (uint8_t)((rolling_counter & 0x0Fu) << 4u));
}

uint8_t ecu_cm200_next_rolling_counter(uint8_t rolling_counter)
{
    return (uint8_t)((rolling_counter + 1u) & 0x0Fu);
}

bool ecu_cm200_packet_enabled(const uint8_t data[ECU_CM200_DATALEN])
{
    return ((data != NULL) && ((data[5] & 0x01u) != 0u));
}

int16_t ecu_cm200_packet_torque(const uint8_t data[ECU_CM200_DATALEN])
{
    uint16_t encoded;

    if(data == NULL)
    {
        return 0;
    }
    encoded = (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8u));
    return (int16_t)encoded;
}

bool ecu_cm200_update_unlock(bool torque_allowed, uint8_t *disable_unlock_cycles)
{
    if(disable_unlock_cycles == NULL)
    {
        return false;
    }

    if(!torque_allowed)
    {
        *disable_unlock_cycles = ECU_CM200_DISABLE_UNLOCK_CYCLES;
        return false;
    }

    if(*disable_unlock_cycles > 0u)
    {
        (*disable_unlock_cycles)--;
        return false;
    }

    return true;
}

int16_t ecu_torque_slew_limit(int16_t current_0p1nm,
                              int16_t target_0p1nm,
                              uint16_t rise_step_0p1nm,
                              uint16_t fall_step_0p1nm)
{
    int32_t current = current_0p1nm;
    int32_t target = target_0p1nm;

    if(target > current)
    {
        int32_t next = current + (int32_t)rise_step_0p1nm;
        return (int16_t)((next < target) ? next : target);
    }
    if(target < current)
    {
        int32_t next = current - (int32_t)fall_step_0p1nm;
        return (int16_t)((next > target) ? next : target);
    }
    return current_0p1nm;
}

void ecu_cm200_supervisor_init(ecu_cm200_supervisor_t *supervisor)
{
    if(supervisor == NULL)
    {
        return;
    }
    memset(supervisor, 0, sizeof(*supervisor));
}

#if ECU_TEST_RELAXED
/* Nothing here latches until the tries are used up. Lost feedback, also at
 * power-up, only waits for the inverter: that is a CAN problem. */
static bool cm200_supervisor_retry(ecu_cm200_supervisor_t *s, bool controller_on,
                                   bool feedback_ready, bool fault_now, uint32_t now_ms)
{
    if(s->runtime_fault_latched)
    {
        return true;
    }
    if(fault_now)
    {
        s->fault_seen_tick = now_ms;
        if(!s->fault)
        {
            s->fault = true;
            s->fault_counted = false;
            s->fault_tick = now_ms;
        }
        if(controller_on && !s->fault_counted)
        {
            s->fault_counted = true;
            if(s->fault_count >= ECU_CM200_FAULT_RETRIES)
            {
                s->runtime_fault_latched = true;
                return true;
            }
            s->fault_count++;
        }
    }
    else if(s->fault && ((uint32_t)(now_ms - s->fault_seen_tick) >= ECU_CM200_FAULT_CLEAR_MS))
    {
        s->fault = false;
    }
    if(!s->fault && ((uint32_t)(now_ms - s->fault_seen_tick) >= ECU_CM200_FAULT_FORGET_MS))
    {
        s->fault_count = 0u;
    }
    s->power_off = s->fault && (s->power_off || !controller_on ||
        ((uint32_t)(now_ms - s->fault_tick) >= ECU_CM200_FAULT_POWER_OFF_MS));

    if(!controller_on)
    {
        s->ever_ready = false;
        s->feedback_lost = false;
        return true;
    }
    if(feedback_ready)
    {
        s->ever_ready = true;
        s->feedback_lost = false;
    }
    else if(s->ever_ready && !s->feedback_lost)
    {
        s->feedback_lost = true;
        s->feedback_lost_tick = now_ms;
    }
    return s->fault || !s->ever_ready || (s->feedback_lost &&
        ((uint32_t)(now_ms - s->feedback_lost_tick) >= ECU_CM200_FEEDBACK_HOLD_MS));
}
#endif

bool ecu_cm200_supervisor_update(ecu_cm200_supervisor_t *supervisor,
                                 bool controller_on,
                                 bool feedback_ready,
                                 bool immediate_fault,
                                 uint32_t now_ms)
{
    if(supervisor == NULL)
    {
        return true;
    }
#if ECU_TEST_RELAXED
    return cm200_supervisor_retry(supervisor, controller_on, feedback_ready,
                                  immediate_fault, now_ms);
#endif

    if(!controller_on)
    {
        if(!supervisor->startup_timeout_latched && !supervisor->runtime_fault_latched)
        {
            supervisor->controller_power_seen = false;
            supervisor->ever_ready = false;
            supervisor->feedback_lost = false;
            supervisor->controller_power_tick = now_ms;
        }
        return true;
    }

    if(!supervisor->controller_power_seen)
    {
        supervisor->controller_power_seen = true;
        supervisor->controller_power_tick = now_ms;
    }

    if(immediate_fault)
    {
        supervisor->runtime_fault_latched = true;
    }
    else if(feedback_ready)
    {
        supervisor->ever_ready = true;
        supervisor->feedback_lost = false;
    }
    else if(supervisor->ever_ready)
    {
        if(!supervisor->feedback_lost)
        {
            supervisor->feedback_lost = true;
            supervisor->feedback_lost_tick = now_ms;
        }
        if((uint32_t)(now_ms - supervisor->feedback_lost_tick) >=
           ECU_CM200_FEEDBACK_HOLD_MS)
        {
            supervisor->runtime_fault_latched = true;
        }
    }
    else if((uint32_t)(now_ms - supervisor->controller_power_tick) >
            ECU_CM200_STARTUP_GRACE_MS)
    {
        supervisor->startup_timeout_latched = true;
    }

    return (!supervisor->ever_ready ||
            supervisor->startup_timeout_latched ||
            supervisor->runtime_fault_latched);
}

bool ecu_heartbeat_expired(uint32_t last_tick, uint32_t now_tick, uint32_t max_age_ms)
{
    return ((uint32_t)(now_tick - last_tick) > max_age_ms);
}

bool ecu_can_rx_fault_may_clear(bool fault_active,
                                uint32_t fault_tick,
                                uint32_t now_tick,
                                uint32_t hold_ms,
                                uint32_t accepted_at_fault,
                                uint32_t accepted_now)
{
    return fault_active &&
           ((uint32_t)(now_tick - fault_tick) >= hold_ms) &&
           (accepted_now != accepted_at_fault);
}

void ecu_persistent_fault_init(ecu_persistent_fault_t *filter, uint32_t now)
{
    if(filter == NULL)
    {
        return;
    }
    filter->tripped = true;
    filter->active = true;
    filter->since = now;
    filter->clear_since = now;
}

bool ecu_persistent_fault_update(ecu_persistent_fault_t *filter,
                                 bool fault_now,
                                 uint32_t now,
                                 uint32_t persist_ms,
                                 uint32_t recover_ms)
{
    if(filter == NULL)
    {
        return true;
    }
    if(fault_now)
    {
        filter->clear_since = now;
        if(!filter->active)
        {
            filter->active = true;
            filter->since = now;
        }
        if((uint32_t)(now - filter->since) >= persist_ms)
        {
            filter->tripped = true;
        }
    }
    else if((uint32_t)(now - filter->clear_since) >= recover_ms)
    {
        filter->active = false;
        filter->tripped = false;
    }
    return filter->tripped;
}

ecu_fault_inputs_t ecu_rtd_hold_faults(ecu_persistent_fault_t *hold,
                                       const ecu_fault_inputs_t *faults,
                                       bool cm200_not_ready,
                                       bool rtd_active,
                                       uint32_t now)
{
    if((hold == NULL) || (faults == NULL))
    {
        return (ecu_fault_inputs_t){ .hard_fault = true };
    }

    ecu_fault_inputs_t out = *faults;
    if(!rtd_active)
    {
        /* Arming needs everything clean, as before. */
        out.cm200_fault = faults->cm200_fault || cm200_not_ready;
        hold->active = false;
        hold->tripped = false;
        hold->clear_since = now;
        return out;
    }

    const bool transient = faults->ams_fault || faults->canbus_fault ||
        faults->canbus_rx_fault || faults->canbus_tx_fault ||
        faults->apps_fault || faults->bse_fault || cm200_not_ready;
    const bool lost = ecu_persistent_fault_update(hold, transient, now,
                                                  ECU_RTD_FAULT_HOLD_MS,
                                                  ECU_RTD_FAULT_RECOVER_MS);
    out.ams_fault = lost;
    out.canbus_fault = false;
    out.canbus_rx_fault = false;
    out.canbus_tx_fault = false;
    out.apps_fault = false;
    out.bse_fault = false;
    out.bppc_fault = false;
    return out;
}

bool ecu_hv_active(bool was_active, int16_t bus_0p1v, uint32_t age_ms)
{
    if(age_ms > ECU_HV_MAX_AGE_MS)
    {
        return false;
    }
    return bus_0p1v >= (was_active ? ECU_HV_OFF_0P1V : ECU_HV_ON_0P1V);
}

bool ecu_hv_bms_warning(ecu_persistent_fault_t *filter, bool bms_ok_low,
                        int16_t bus_0p1v, uint32_t age_ms, uint32_t now)
{
    return ecu_persistent_fault_update(filter,
        bms_ok_low && (age_ms <= ECU_HV_MAX_AGE_MS) && (bus_0p1v > ECU_HV_BMS_WARN_0P1V),
        now, ECU_HV_BMS_WARN_MS, 0u);
}
