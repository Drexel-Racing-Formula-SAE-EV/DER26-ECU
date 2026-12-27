/* Pedal-to-command timing with the real filter, event and slew code: the old
 * 10 ms cycle against 2 ms sampling. Prints delays; checks they improved.
 * Author: Mahad Faisal* (2026) */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "logic/pedals/ecu_pedal_event.h"
#include "logic/faults/ecu_safety.h"
#include "drivers/sensors/poten.h"
static unsigned fails;
#define CHECK(c) do { if(!(c)) { fails++; printf("FAIL line %d: %s\n", __LINE__, #c); } } while(0)
typedef struct { double first, settled; unsigned commands; } delay_t;
static delay_t run(bool fast, int phase, double from, double to, double noise)
{
    poten_t p; poten_init(&p, 0u, 4000u, NULL);
    ecu_pedal_event_t last = {0}; delay_t d = {-1, -1, 0};
    int previous = -1; unsigned entry = 0, last_entry = 0; int16_t torque = 0; const int step = 300 + phase;
    for(unsigned t = 0; t < 900; t += fast ? 2u : 10u)
    {
        const double pedal = ((int)t >= step) ? to : from;
        const double value = pedal + noise * ((rand() % 2001) / 1000.0 - 1.0);
        p.count = (uint16_t)(fmin(fmax(value, 0), 100) * 40.0);
        const int percent = (int)poten_get_percent(&p);
        const bool due = (t - entry) >= 10u;
        if(!due && t != 0 && !(fast && ecu_pedal_event(&last, percent, true, t - entry))) continue;
        last.was_event = !due; entry = t;
        torque = ecu_torque_slew_limit(torque, (int16_t)(percent * 15), fast ? ecu_pedal_slew_step(100u, t - last_entry) : 100u,
                                       fast ? ecu_pedal_slew_step(200u, t - last_entry) : 200u);
        last_entry = t; last.commanded_percent = percent; last.torque_active = true;
        if((int)t >= step)
        {
            d.commands++;
            if(d.first < 0 && abs(percent - previous) >= 2) d.first = t - step;
            if(d.settled < 0 && fabs(percent - to) <= 1.0) d.settled = t - step;
        }
        else previous = percent;
    }
    return d;
}
int main(void)
{
    const double cases[][2] = {{0, 100}, {100, 0}, {40, 60}, {60, 40}};
    for(unsigned c = 0; c < 4; c++)
    {
        double w[2][2] = {{0}};
        for(int f = 0; f < 2; f++) for(int ph = 0; ph < 10; ph++)
        { delay_t d = run(f, ph, cases[c][0], cases[c][1], 0.0); w[f][0] = fmax(w[f][0], d.first); w[f][1] = fmax(w[f][1], d.settled); }
        printf("pedal %3.0f -> %3.0f %%: first change old <=%2.0f ms, new <=%2.0f ms; pedal value settled old <=%3.0f ms, new <=%2.0f ms\n",
               cases[c][0], cases[c][1], w[0][0], w[1][0], w[0][1], w[1][1]);
        CHECK(w[1][0] <= 6 && w[1][1] <= 30 && w[1][1] < w[0][1]);
    }
    delay_t steady = run(true, 0, 50, 50, 1.0); printf("steady pedal, +/-1 %% noise: %u commands in 600 ms (60 = normal rate)\n", steady.commands); CHECK(steady.commands <= 75u);
    /* slew rate does not depend on how often it runs */
    int16_t a = 0, b = 0;
    for(int i = 0; i < 10; i++) { a = ecu_torque_slew_limit(a, 1500, 100, 200); }
    for(int i = 0; i < 50; i++) { b = ecu_torque_slew_limit(b, 1500, ecu_pedal_slew_step(100, 2), 200); }
    CHECK(a == b);
    ecu_pedal_event_t l = {50, false, false}; CHECK(!ecu_pedal_event(&l, 90, true, 2)); CHECK(!ecu_pedal_event(&l, 50, false, 2));
    l.torque_active = true; l.was_event = true; CHECK(ecu_pedal_event(&l, 50, false, 2)); CHECK(!ecu_pedal_event(&l, 90, true, 2)); CHECK(ecu_pedal_event(&l, 90, true, 4)); CHECK(!ecu_pedal_event(&l, 51, true, 8));
    printf("PEDAL EVENT TEST %s\n", fails ? "FAILED" : "PASSED"); return fails != 0;
}
