/* Short faults must not drop ready-to-drive (which also pulses the AIRs open);
 * lasting or real ones must. Torque is cut at once in every case. Author: Mahad Faisal* (2026) */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "config/ecu_config.h"
#include "logic/faults/ecu_safety.h"

static const uint32_t row[] = { ECU_FAULT_AMS_HEALTH | ECU_FAULT_AMS_NO_TORQUE, ECU_FAULT_CAN_RX,
    ECU_FAULT_CM200_NOT_READY, ECU_FAULT_PEDAL, ECU_FAULT_BRAKE, ECU_FAULT_BRAKE_AND_PEDAL,
    ECU_FAULT_IMD, ECU_FAULT_BMS, ECU_FAULT_BSPD, ECU_FAULT_HARD_FAULT, ECU_FAULT_CM200_FAULT };
typedef enum { AMS, CANRX, CM200, APPS, BSE, BPPC, IMD, BMS, BSPD, HARD, CM200_LATCH } kind_t;

/* Fault for `ms` out of every `every` ms, 20 ms RTD task. Returns ms to RTD loss, 0 = kept. */
static uint32_t run(kind_t k, uint32_t ms, uint32_t every)
{
    ecu_persistent_fault_t hold = {0};
    rtd_state_t state = RTD_ENABLED;
    for(uint32_t t = 0u; t < 5000u; t += 20u)
    {
        const bool on = (t >= 1000u) && ((every == 0u) ? (t < 1000u + ms) : (((t - 1000u) % every) < ms));
        const uint32_t f = on ? row[k] : 0u;
        assert(ecu_torque_allowed(f, true, state) == !on);
        const ecu_rtd_inputs_t in = { .tsal = true, .cascadia_ok = true,
            .faulted = ecu_rtd_faulted(&hold, f, true, t) };
        const ecu_rtd_step_t s = ecu_rtd_step(state, 0u, &in, t);
        if(s.state != RTD_ENABLED) { assert(s.trip_pulse_requested); return t - 1000u + 1u; }
    }
    return 0u;
}

int main(void)
{
    for(int k = AMS; k <= BSE; k++)
    {
        assert(run((kind_t)k, 20u, 0u) == 0u);
        assert(run((kind_t)k, ECU_RTD_FAULT_HOLD_MS - 20u, 0u) == 0u);
        const uint32_t lost = run((kind_t)k, 4000u, 0u);
        assert((lost >= ECU_RTD_FAULT_HOLD_MS) && (lost <= ECU_RTD_FAULT_HOLD_MS + 21u));
        assert(run((kind_t)k, 20u, 200u) == 0u);     /* a blip every 200 ms */
        assert(run((kind_t)k, 60u, 100u) != 0u);     /* mostly bad: lost */
    }
    assert(run(BPPC, 4000u, 0u) == 0u);
    for(int k = IMD; k <= CM200_LATCH; k++) assert(run((kind_t)k, 20u, 0u) == 1u);

    /* Arming still needs every input clean. */
    ecu_persistent_fault_t hold = {0};
    assert(ecu_rtd_faulted(&hold, ECU_FAULT_AMS_NO_TORQUE, false, 0u));
    assert(ecu_rtd_faulted(&hold, ECU_FAULT_CM200_NOT_READY, false, 0u));
    assert(!ecu_rtd_faulted(&hold, 0u, false, 0u));
    /* HV with BMS_OK low warns after 5 s, not while the bus discharges. */
    ecu_persistent_fault_t hv = {0};
    for(uint32_t t = 0u; t <= 6000u; t += 10u)
        assert(ecu_hv_bms_warning(&hv, true, 2200, 10u, t) == (t >= ECU_HV_BMS_WARN_MS));
    assert(!ecu_hv_bms_warning(&hv, false, 2200, 10u, 6010u));
    for(uint32_t t = 6020u; t <= 20000u; t += 10u)
    {
        const int16_t volts = (t < 9000u) ? 2200 : 400;
        assert(!ecu_hv_bms_warning(&hv, true, volts, 10u, t));
        assert(!ecu_hv_bms_warning(&(ecu_persistent_fault_t){0}, true, 2200, ECU_HV_MAX_AGE_MS + 1u, t));
    }
    puts("PASS ready-to-drive fault hold");
    return 0;
}
