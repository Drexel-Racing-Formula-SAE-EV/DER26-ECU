/* The measured-current limiter against the ECU rig's motor and pack, for every
 * mix of speed, bus voltage, efficiency and current delay. The real tasks run.
 * usage: limiter_sim [check]   check: fail when the response is out of bounds
 * Author: Mahad Faisal* (2026) */
#define RIG_MAIN rig_main
#include "ecu_rig.c"
#include <sys/mman.h>
#include <sys/wait.h>
#include <unistd.h>

typedef struct { double peak, reach, again, hold, least; unsigned ecu_trips, ams_trips, off; } result_t;
typedef struct { double rpm, volts, eff; uint32_t delay; } point_t;
static double level;                /* current that counts as at the limit */
static uint32_t over85, over120, t0, reached;
static result_t *out;

/* One millisecond. The AMS opens the AIRs at 85 A for 500 ms or 120 A for 100 ms. */
static void step(void)
{
    app.cool_heartbeat_tick = T;
    bus_step(); ams_step(); run_tasks();
    over85 = amps > 85 ? over85 + 1u : 0u;
    over120 = amps > 120 ? over120 + 1u : 0u;
    if(over85 == 500u || over120 == 100u) out->ams_trips++;
    if(amps > out->peak) out->peak = amps;
    if(!reached && amps >= level) reached = T - t0;
    T++;
}
static void run(uint32_t ms) { while(ms--) step(); }
static double seconds(void) { return reached ? reached / 1000.0 : 9.99; }

/* Full pedal from rest, hold, lift for 0.7 s, full pedal again. */
static void press(const point_t *p)
{
    /* The motor cannot reach the limit at low speed: count its own steady current. */
    const double most = ECU_WHEELS_UP_MOTORING_CEILING_0P1NM * .1 * p->rpm * .10472 / p->eff / p->volts + 1;
    level = .9 * fmin(ECU_CHAR_CURRENT_LIMIT_A, most);
    t0 = T; reached = 0; throttle_pct = 100; run(8000);
    out->reach = seconds();
    double sum = 0; for(int i = 0; i < 1000; i++) { step(); sum += amps; }
    out->hold = sum / 1000 / fmin(ECU_CHAR_CURRENT_LIMIT_A, most);
    throttle_pct = 0; run(700);
    t0 = T; reached = 0; throttle_pct = 100; run(3000);
    out->again = seconds();
}
/* The wheels slip: 2.5 times the speed in 150 ms, held for 300 ms, and back. */
static void slip(const point_t *p)
{
    throttle_pct = 100; run(6000); out->least = 1e9;
    for(int i = 0; i < 2000; i++)
    { const double k = i < 150 ? i / 150. : i < 450 ? 1 : i < 650 ? (650 - i) / 200. : 0;
      rpm = fmin(6000, p->rpm * (1 + 1.5 * k)); step(); if(cm.cmd * .1 < out->least) out->least = cm.cmd * .1; }
}
/* An AMS without 0x68C: only the 100 ms average. */
static void slow(const point_t *p) { no_fast = true; run(1000); press(p); }
static void stab(const point_t *p)
{ (void)p; for(int i = 0; i < 12; i++) { throttle_pct = i % 2 ? 0 : 100; run(150u + 97u * (unsigned)i % 400u); } }
/* The AMS lowers its limit at once, to 30 A and later to 10 A. */
static void dcl(const point_t *p)
{ (void)p; throttle_pct = 100; run(6000); out->least = 1e9;
  dcl_0p1a = 300; for(int i = 0; i < 2000; i++) { step(); if(cm.cmd * .1 < out->least) out->least = cm.cmd * .1; }
  dcl_0p1a = 100; run(1500); }

int main(int argc, char **argv)
{
    char *args[] = {"limiter_sim", "0", NULL};
    const bool check = argc > 1;
    setenv("RIG_CM_RESTART_MS", "0", 0);
    setenv("RIG_END", "17000", 1);
    (void)rig_main(2, args);
    out = mmap(NULL, sizeof *out, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    static const struct { const char *name; void (*f)(const point_t *); } kinds[] = {
        {"full pedal", press}, {"wheel slip", slip}, {"pedal stabs", stab}, {"AMS limit drop", dcl}, {"0x681 only", slow}};
    static const double speeds[] = {0, 500, 1500, 3000, 4500, 6000}, volts[] = {180, 220, 250}, effs[] = {.75, .92};
    static const uint32_t delays[] = {20, 50, 100};
    int bad = 0;
    printf("limit %.0f A, %d runs per line\n", (double)ECU_CHAR_CURRENT_LIMIT_A, 6 * 3 * 2 * 3);
    for(unsigned k = 0; k < 5; k++)
    {
        result_t worst = {.least = 1e9, .hold = 1e9}; double sum = 0, sum2 = 0, low = 1e9; int n = 0, crashed = 0;
        for(unsigned i = 0; i < 6 * 3 * 2 * 3; i++)
        {
            const point_t p = {speeds[i % 6], volts[i / 6 % 3], effs[i / 18 % 2], delays[i / 36]};
            memset(out, 0, sizeof *out);
            fflush(stdout);
            const pid_t pid = fork();
            if(pid == 0)
            {
                throttle_pct = 0; rpm = p.rpm; bus_v = p.volts; motor_eff = p.eff; amps_delay = p.delay; amps_noise = 1.5; rpm_noise = p.rpm > 0 ? 10 : 0;
                run(1500);
                out->peak = 0; const unsigned trips = app.char_limiter.trip_count; const int off = cmds_off;
                kinds[k].f(&p);
                out->ecu_trips = app.char_limiter.trip_count - trips; out->off = (unsigned)(cmds_off - off);
                _exit(0);
            }
            int status; waitpid(pid, &status, 0); crashed += status != 0;
            if(getenv("SIM_ALL")) printf("  %-14s %4.0f rpm %3.0f V eff %.2f delay %3u: peak %5.1f A reach %.3f again %.3f hold %.2f least %.1f trips %u/%u\n", kinds[k].name,
                p.rpm, p.volts, p.eff, p.delay, out->peak, out->reach, out->again, out->hold, out->least, out->ecu_trips, out->ams_trips);
            if(out->peak > worst.peak) worst.peak = out->peak;
            if(out->reach > worst.reach) worst.reach = out->reach;
            if(out->again > worst.again) worst.again = out->again;
            if(out->least < low) low = out->least;
            if(p.rpm >= 1500 && out->hold < worst.hold) worst.hold = out->hold;
            worst.ecu_trips += out->ecu_trips; worst.ams_trips += out->ams_trips;
            if(p.rpm > 0) { sum += out->reach; sum2 += out->again; n++; }
        }
        printf("%-14s | peak %5.1f A | trips ECU %u AMS %u", kinds[k].name, worst.peak, worst.ecu_trips, worst.ams_trips);
        if(k == 0 || k == 4) printf(" | time to 90 %% of the limit: %.2f s average, %.2f s worst | after a lift %.2f s average, %.2f s worst | lowest current held %.0f %% of the limit",
            sum / n, worst.reach, sum2 / n, worst.again, worst.hold * 100);
        if(k == 1 || k == 3) printf(" | lowest torque %.1f Nm", low);
        printf("\n");
        bad += crashed || worst.ecu_trips || worst.ams_trips || (k == 0 && (worst.reach > .8 || sum / n > .40 || worst.again > .40 || worst.hold < .93 || worst.hold > 1));
    }
    if(check && bad) { puts("FAIL limiter simulation"); return 1; }
    if(check) puts("PASS limiter simulation");
    return 0;
}
