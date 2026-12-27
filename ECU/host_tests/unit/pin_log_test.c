/* Fault input pins: first edge, shortest pulse, the cap and the end of a burst.
 * Author: Mahad Faisal* (2026) */
#include <assert.h>
#include <stdio.h>
#include "app/logging/ecu_pin_log.h"

int main(void)
{
    ecu_pin_burst_t b;
    assert(!ecu_pin_log_take(ECU_PIN_BSPD, 0u, &b));
    /* a 42 us fault, then one of 1.2 ms */
    assert(!ecu_pin_log_edge(ECU_PIN_BSPD, true, 5000u, 990u));
    assert(!ecu_pin_log_edge(ECU_PIN_BSPD, false, 5001u, 32u));
    assert(!ecu_pin_log_edge(ECU_PIN_BSPD, true, 5003u, 0u));
    assert(!ecu_pin_log_edge(ECU_PIN_BSPD, false, 5004u, 200u));
    assert(!ecu_pin_log_take(ECU_PIN_BSPD, 5010u, &b));     /* not over yet */
    assert(!ecu_pin_log_take(ECU_PIN_IMD, 5200u, &b));      /* another pin */
    assert(ecu_pin_log_take(ECU_PIN_BSPD, 5110u, &b));
    assert(b.edges == 4u && b.first_ms == 5000u && b.first_us == 990u && b.last_ms == 5004u);
    assert(b.shortest_us == 42u && !b.capped);
    assert(!ecu_pin_log_take(ECU_PIN_BSPD, 9000u, &b));     /* once */
    /* a fault that stays: no pulse ended */
    assert(!ecu_pin_log_edge(ECU_PIN_IMD, true, 7000u, 1u));
    assert(ecu_pin_log_take(ECU_PIN_IMD, 7100u, &b) && b.edges == 1u && b.shortest_us == UINT32_MAX);
    /* too short to see: both edges read the same level */
    assert(!ecu_pin_log_edge(ECU_PIN_INVERTER, false, 7000u, 1u));
    assert(ecu_pin_log_take(ECU_PIN_INVERTER, 7100u, &b) && b.edges == 1u && b.shortest_us == UINT32_MAX);
    /* noise: at most 8 interrupts a cycle, one row a second */
    unsigned rows = 0u, interrupts = 0u;
    for(uint32_t ms = 10000u; ms < 15000u; ms += 10u)
    {
        bool full = false;
        for(unsigned i = 0u; (i < 500u) && !full; i++, interrupts++)
        {
            full = ecu_pin_log_edge(ECU_PIN_BMS, (i & 1u) == 0u, ms + (i * 20u) / 1000u, (uint16_t)((i * 20u) % 1000u));
        }
        assert(full);
        if(ecu_pin_log_take(ECU_PIN_BMS, ms + 9u, &b)) { rows++; assert(b.capped && b.shortest_us == 20u); }
    }
    assert(interrupts <= 500u * ECU_PIN_EDGES_PER_CYCLE && rows >= 4u && rows <= 5u);
    puts("PASS fault input pins: first edge, shortest pulse, cap, burst end");
    return 0;
}
