/* Pedal to CAN frame, through the real pedal and CAN tasks of the ECU rig.
 * Author: Mahad Faisal* (2026) */
#define RIG_MAIN rig_main
#include "ecu_rig.c"
#include "logic/pedals/ecu_pedal_curve.h"
#include <assert.h>

static void run(uint32_t ms)
{
    for(const uint32_t end = T + ms; T < end; T++)
    {
        app.cool_heartbeat_tick = T;
        bus_step();
        ams_step();
        run_tasks();
    }
}

/* What the CM200 capability message does just before the commit. */
static enum { CAP_KEEP, CAP_VALUE, CAP_STALE, CAP_MISSING } cap_event;
static int cap_0p1nm;
static void capability_changes(void)
{
    cm200_frame_health_t *cap = &app.board.cm200.frame[CM200_FRAME_TORQUE_CAPABILITY];
    uint8_t d[8] = {0};
    if(cap_event == CAP_VALUE)
    {
        le(d, cap_0p1nm);
        rx(CM200_TORQUE_CAP_CAN_ID, d);
    }
    else if(cap_event == CAP_STALE)
    {
        cap->last_rx_tick = HAL_GetTick() - 2000u;
    }
    else if(cap_event == CAP_MISSING)
    {
        cap->valid = false;
    }
}

/* The capability changes on every commit for 30 ms. Returns the lowest command
 * the inverter saw and checks why it was refused. */
static int lowest_command(int event, int value, uint32_t reason)
{
    run(3000u);
    assert(cm.cmd == app.cm200_target_torque_0p1nm && cm.cmd > 500);
    const uint32_t rejected = app.board.canbus.commit_rejections;
    int lowest = cm.cmd;
    cap_event = event;
    cap_0p1nm = value;
    for(int i = 0; i < 30; i++)
    {
        run(1u);
        if(cm.cmd < lowest) lowest = cm.cmd;
    }
    cap_event = CAP_KEEP;
    if(reason != 0u)
    {
        assert(app.board.canbus.commit_rejections > rejected);
        assert(app.board.canbus.last_rejection_reason == reason);
    }
    else
    {
        assert(app.board.canbus.commit_rejections == rejected);
    }
    return lowest;
}

/* Inject a fresh positive DCL at mailbox readiness, after APPS computed torque. */
static void lower_dcl_before_commit(void)
{
    app.board.ams.power_consumer.active_immediate.discharge.current_limit_a = 5.0f;
    before_commit = NULL;
}

static int mailbox_torque(void)
{
    assert(mb.busy && mb.id == CM_CANBUS_ID);
    return (int16_t)(mb.d[0] | (mb.d[1] << 8));
}

static void assert_late_dcl(void)
{
    run(1000u);
    const int previous_nm = cm.cmd;
    assert(previous_nm > 500);
    before_commit = lower_dcl_before_commit;
    for(unsigned i = 0; i < 30u && before_commit != NULL; i++)
    {
        run(1u);
    }
    assert(before_commit == NULL && app.cm200_target_torque_0p1nm > 500);
    /* Inspect the first mailbox load before the next current-monitor cycle. */
    const int limited_nm = mailbox_torque();
    assert(limited_nm > 0 && limited_nm < previous_nm / 2);
}

int main(void)
{
    const int16_t ceiling = ECU_WHEELS_UP_MOTORING_CEILING_0P1NM;
    int16_t previous = 0;
    for(uint8_t pedal = 0u; pedal <= 100u; pedal++)
    {
        const int16_t linear = ecu_pedal_torque_request(pedal, ceiling, false);
        const int16_t squared = ecu_pedal_torque_request(pedal, ceiling, true);
        assert(linear == (pedal * ceiling) / 100);
        assert(squared >= previous && squared <= linear);
        previous = squared;
    }
    assert(ecu_pedal_torque_request(0u, ceiling, true) == 0);
    assert(ecu_pedal_torque_request(50u, ceiling, true) == ceiling / 4);
    assert(previous == ceiling);

    char *args[] = {"torque_path_test", "0", NULL};
    setenv("RIG_CM_RESTART_MS", "0", 1);
    assert(rig_main(2, args) == 0);     /* leaves the car driving at 40 % pedal */
    before_commit = capability_changes;

    /* The CM200 capability changes between the command and its commit. */
    const int driving = cm.cmd;
    assert(lowest_command(CAP_VALUE, 2400, 0u) == driving);            /* rises */
    assert(lowest_command(CAP_VALUE, driving + 10, 0u) == driving);    /* falls, still fits */
    assert(lowest_command(CAP_VALUE, driving, 0u) == driving);
    assert(lowest_command(CAP_VALUE, driving - 10, ECU_CLAMP_REASON_CM200_CAPABILITY_CHANGED) == 0);
    assert(lowest_command(CAP_VALUE, -10, ECU_CLAMP_REASON_INPUT_INVALID) == 0);
    assert(lowest_command(CAP_STALE, 0, ECU_CLAMP_REASON_INPUT_INVALID) == 0);
    assert(lowest_command(CAP_MISSING, 0, ECU_CLAMP_REASON_INPUT_INVALID) == 0);

    /* All of the pedal is used: 0 % asks for nothing, 100 % for the ceiling. */
    before_commit = NULL;
    int last_throttle = -1, last_target = 0;
    unsigned seen = 0u;
    throttle_pct = 0;
    run(200u);
    for(double pedal = 0; pedal <= 100; pedal += .5)
    {
        throttle_pct = pedal;
        run(60u);
        const int target = (app.throttle == 0) ? cm.cmd : app.cm200_target_torque_0p1nm;
        assert(target == app.throttle * ECU_WHEELS_UP_MOTORING_CEILING_0P1NM / 100);
        assert(app.throttle >= last_throttle && target >= last_target);
        last_throttle = app.throttle;
        last_target = target;
        if(app.throttle == 0 && target == 0) seen |= 1u;
        if(app.throttle == 50 && target == 750) seen |= 2u;
        if(app.throttle == 100 && target == 1500) seen |= 4u;
    }
    assert(seen == 7u);

    assert_late_dcl();

    puts("PASS torque path");
    return 0;
}
