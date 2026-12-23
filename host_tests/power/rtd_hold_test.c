/* Short faults must not drop ready-to-drive (which also pulses the AIRs open);
 * lasting or real ones must. Torque is cut at once in every case. */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "config/ecu_config.h"
#include "logic/faults/ecu_safety.h"

typedef enum { AMS, CANRX, CM200, APPS, BSE, BPPC, IMD, BMS, BSPD, HARD, CM200_LATCH } kind_t;

/* Fault for `ms` out of every `every` ms, 20 ms RTD task. Returns ms to RTD loss, 0 = kept. */
static uint32_t run(kind_t k, uint32_t ms, uint32_t every)
{
    ecu_persistent_fault_t hold = {0};
    rtd_state_t state = RTD_ENABLED;
    for(uint32_t t = 0u; t < 5000u; t += 20u)
    {
        const bool on = (t >= 1000u) && ((every == 0u) ? (t < 1000u + ms) : (((t - 1000u) % every) < ms));
        ecu_fault_inputs_t f = {0};
        f.ams_fault = on && k == AMS;       f.canbus_rx_fault = on && k == CANRX;
        f.apps_fault = on && k == APPS;     f.bse_fault = on && k == BSE;
        f.bppc_fault = on && k == BPPC;     f.imd_fail = on && k == IMD;
        f.bms_fail = on && k == BMS;        f.bspd_fail = on && k == BSPD;
        f.hard_fault = on && k == HARD;     f.cm200_fault = on && k == CM200_LATCH;
        const bool not_ready = on && k == CM200;
        ecu_torque_inputs_t q = { .cascadia_ok = true, .rtd_mode = state,
            .hard_fault = f.hard_fault, .apps_fault = f.apps_fault, .bppc_fault = f.bppc_fault,
            .bse_fault = f.bse_fault, .ams_fault = f.ams_fault, .canbus_rx_fault = f.canbus_rx_fault,
            .imd_fail = f.imd_fail, .bms_fail = f.bms_fail, .bspd_fail = f.bspd_fail,
            .cm200_fault = f.cm200_fault || not_ready };
        assert(ecu_torque_allowed(&q) == !on);
        const ecu_rtd_inputs_t in = { .tsal = true, .cascadia_ok = true,
            .faults = ecu_rtd_hold_faults(&hold, &f, not_ready, true, t) };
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
    ecu_fault_inputs_t f = { .ams_fault = true };
    ecu_fault_inputs_t o = ecu_rtd_hold_faults(&hold, &f, true, false, 0u);
    assert(o.ams_fault && o.cm200_fault);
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
