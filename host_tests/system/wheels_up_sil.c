/* Replay an AMS mailbox capture through the production ECU CAN decoder. */
#include "drivers/ams_link/ams.h"
#include "drivers/cm200.h"
#include "logic/faults/ecu_safety.h"
#include "logic/torque/ecu_pack_current_calibration.h"
#include "logic/torque/ecu_current_residual_monitor.h"

#include <assert.h>
#include <stdio.h>

#if defined(DER26_STM32_SIL)
#include "config/ecu_config.h"
#include "mailbox.h"
_Static_assert(ECU_OUTPUTS_INHIBITED, "SIL requires an inhibited ECU profile");
#endif

/* Virtual bus only. Feed synchronized counter echoes and the live 60S
 * voltage to the production CM200 parser before evaluating the model. */
static void replay_inverter(cm200_t *cm, uint16_t voltage, uint32_t tick)
{
    cm200_init(cm);
    uint8_t state[8] = {5,0,1,0,0,0x10,0,1};
    uint8_t timer[8] = {0,0,0,0,0xe8,3,0,0};
    const uint8_t vdc[8] = {(uint8_t)voltage, (uint8_t)(voltage >> 8)};
    const uint8_t speed[8] = {0,0,0xdc,5};
    const uint8_t cap[8] = {100,0,0,0};
    const uint8_t zero[8] = {0};
    const uint8_t temp[8] = {200,0,210,0,220};
    cm200_note_command_tx(cm, 0, false, 0, tick - 10u);
    assert(cm200_parse_can_frame(cm, CM200_MOTOR_POSITION_CAN_ID, true, 8, speed, tick-10u));
    assert(cm200_parse_can_frame(cm, CM200_TEMPERATURES_3_CAN_ID, true, 8, temp, tick-9u));
    assert(cm200_parse_can_frame(cm, CM200_VOLTAGE_CAN_ID, true, 8, vdc, tick-9u));
    assert(cm200_parse_can_frame(cm, CM200_INTERNAL_STATES_CAN_ID, true, 8, state, tick-8u));
    assert(cm200_parse_can_frame(cm, CM200_FAULTS_CAN_ID, true, 8, zero, tick-7u));
    assert(cm200_parse_can_frame(cm, CM200_TORQUE_TIMER_CAN_ID, true, 8, timer, tick-6u));
    assert(cm200_parse_can_frame(cm, CM200_TORQUE_CAP_CAN_ID, true, 8, cap, tick-6u));
    cm200_note_command_tx(cm, 1, false, 0, tick-5u);
    state[5] = 0x20;
    timer[4] += 3;
    assert(cm200_parse_can_frame(cm, CM200_INTERNAL_STATES_CAN_ID, true, 8, state, tick-4u));
    assert(cm200_parse_can_frame(cm, CM200_TORQUE_TIMER_CAN_ID, true, 8, timer, tick));
    cm200_update_stale(cm, tick);
    assert(cm200_allows_torque(cm));
}

static bool model_drive_allowed(const ams_t *ams)
{
    const ecu_torque_inputs_t inputs = {
        .cascadia_ok = true,
        .rtd_mode = RTD_ENABLED,
        .ams_fault = !ams_allows_torque(ams),
    };
    return ecu_torque_allowed(&inputs);
}

/* SIL fixture for a separate current-limited supply with a shutdown contact.
 * The fixture owns its current sample; AMS and inverter CAN cannot supply it.
 * These values exercise boundaries in simulation only. */
typedef struct {
    bool interlock_closed;
    bool sample_valid;
    bool trip_latched;
    uint32_t sample_tick;
    int32_t pack_current_0p1a;
} sil_current_supply_t;

static void sil_commissioning_packet(const ams_t *ams, const cm200_t *cm,
                                     sil_current_supply_t *supply, uint32_t tick,
                                     int16_t request, uint8_t command[ECU_CM200_DATALEN])
{
    const bool fresh = supply->sample_valid &&
                       (uint32_t)(tick - supply->sample_tick) <= 20u;
    if(!supply->interlock_closed || !fresh ||
       supply->pack_current_0p1a > 100 || supply->pack_current_0p1a < -20)
    {
        supply->trip_latched = true;
    }

    if(supply->trip_latched || !model_drive_allowed(ams) ||
       !cm200_allows_torque(cm) || request <= 0)
    {
        ecu_cm200_build_disable_packet(command);
        return;
    }
    ecu_cm200_build_torque_packet(command, request > 1500 ? 1500 : request);
}

static void check_commissioning_supply(const ams_t *ams, const cm200_t *cm,
                                       uint32_t tick)
{
    const sil_current_supply_t healthy = {
        .interlock_closed = true, .sample_valid = true,
        .sample_tick = tick - 20u, .pack_current_0p1a = 100,
    };
    uint8_t command[ECU_CM200_DATALEN];
    sil_current_supply_t supply = healthy;
    sil_commissioning_packet(ams, cm, &supply, tick, 1800, command);
    assert(!supply.trip_latched && ecu_cm200_packet_enabled(command));
    assert(ecu_cm200_packet_torque(command) == 1500);
    sil_commissioning_packet(ams, cm, &supply, tick, -50, command);
    assert(!ecu_cm200_packet_enabled(command) && !supply.trip_latched);

    const sil_current_supply_t bad[] = {
        {.interlock_closed = false, .sample_valid = true, .sample_tick = tick},
        {.interlock_closed = true, .sample_valid = false, .sample_tick = tick},
        {.interlock_closed = true, .sample_valid = true, .sample_tick = tick - 21u},
        {.interlock_closed = true, .sample_valid = true, .sample_tick = tick,
         .pack_current_0p1a = 101},
        {.interlock_closed = true, .sample_valid = true, .sample_tick = tick,
         .pack_current_0p1a = -21},
    };
    for(unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i)
    {
        supply = bad[i];
        sil_commissioning_packet(ams, cm, &supply, tick, 50, command);
        assert(supply.trip_latched && !ecu_cm200_packet_enabled(command));
        assert(ecu_cm200_packet_torque(command) == 0);
        supply.interlock_closed = true;
        supply.sample_valid = true;
        supply.sample_tick = tick;
        supply.pack_current_0p1a = 0;
        sil_commissioning_packet(ams, cm, &supply, tick, 50, command);
        assert(!ecu_cm200_packet_enabled(command));
    }

    ams_t ams_fault = *ams;
    ams_fault.bms_ok = false;
    supply = healthy;
    sil_commissioning_packet(&ams_fault, cm, &supply, tick, 50, command);
    assert(!ecu_cm200_packet_enabled(command));
}

static void check_interleaved_inverter(uint32_t tick)
{
    cm200_t inverter;
    cm200_init(&inverter);
    const uint32_t ids[] = {CM200_MOTOR_POSITION_CAN_ID, CM200_VOLTAGE_CAN_ID,
                            CM200_TEMPERATURES_3_CAN_ID, CM200_TORQUE_CAP_CAN_ID};
    const cm200_frame_index_t indices[] = {CM200_FRAME_MOTOR_POSITION, CM200_FRAME_VOLTAGE,
                                           CM200_FRAME_TEMPERATURES_3, CM200_FRAME_TORQUE_CAPABILITY};
    for(unsigned i = 0; i < 4u; ++i)
    {
        uint8_t bytes[8] = {0};
        if(i == 1u) { bytes[0] = 0x98; bytes[1] = 8; }
        cm200_frame_health_t *h = &inverter.frame[indices[i]];
        assert(cm200_parse_can_frame(&inverter, ids[i], true, 8, bytes, tick));
        assert(h->valid && h->sane);
        uint32_t before = h->content_generation;
        if(i == 0u) bytes[0]++; /* Angle alone must not cancel a speed snapshot. */
        assert(cm200_parse_can_frame(&inverter, ids[i], true, 8, bytes, tick + 1u));
        assert(h->rx_count == 2u && h->content_generation == before);
        bytes[i == 0u || i == 2u ? 2 : 0]++;
        assert(cm200_parse_can_frame(&inverter, ids[i], true, 8, bytes, tick + 2u));
        assert(h->content_generation == before + 1u);
        assert(!cm200_parse_can_frame(&inverter, ids[i], true, 7, bytes, tick + 3u));
        assert(!h->valid && !cm200_allows_torque(&inverter));
        assert(cm200_parse_can_frame(&inverter, ids[i], true, 8, bytes, tick + 4u));
        assert(h->content_generation == before + 2u);
    }
    cm200_update_stale(&inverter, tick + 5u + CM200_FAST_STALE_TIMEOUT_MS);
    assert(inverter.frame[CM200_FRAME_VOLTAGE].stale);
}

/* Observe the four replay generations after the virtual command is selected.
 * Keep the production model's unavailable result visible to the monitor.
 * This short replay skips settling to exercise the missing-prediction latch. */
static void observe_current_shadow(const ams_t *ams, const cm200_t *cm,
                                   int16_t torque_dNm, unsigned cycle, uint32_t tick)
{
    static ecu_pack_current_calibration_runtime_t runtime;
    static ecu_current_residual_monitor_t monitor;
    const ecu_current_residual_config_t config = {
        .trip_samples = 3u, .clear_samples = 20u,
        .maximum_measurement_age_us = 200000u,
        .maximum_alignment_error_us = 150000u, .latch_until_reset = true,
    };
    if(cycle == 1u)
    {
        ecu_current_residual_monitor_init(&monitor);
        (void)ecu_pack_current_calibration_qualify(
            &g_ecu_pack_current_calibration, 1u, &runtime);
    }
    const ecu_steady_current_input_t point = {
        .raw_torque_nm = torque_dNm * 0.1f,
        .motor_speed_rpm = cm->motor_speed_rpm,
        .dc_bus_voltage_v = cm->dc_bus_voltage_0p1v * 0.1f,
        .motor_temp_c = cm->motor_temp_0p1c * 0.1f,
        .inverter_temp_c = cm->inverter_hotspot_temp_0p1c * 0.1f,
    };
    ecu_steady_current_output_t estimate = {0};
    const ecu_current_model_status_t status =
        ecu_pack_current_evaluate_steady(&point, &runtime, &estimate);
    const ecu_current_residual_input_t sample = {
        .measured_pack_current_a = ams->pack_current_0p1a * 0.1f,
        .predicted_pack_current_a = estimate.pack_current_a,
        .phase = ECU_CURRENT_MONITOR_STEADY,
        .measurement_timestamp_us = ams->last_electrical_rx_tick * 1000u,
        .command_timestamp_us = tick * 1000u, .now_us = tick * 1000u,
        .source_epoch = 1u, .measurement_sequence = ams->compact_electrical_sequence,
        .measurement_valid = ams->current_valid && ams->compact_electrical_sane,
        .prediction_valid = estimate.output_valid,
    };
    (void)ecu_current_residual_monitor_update(&monitor, &sample, &config);
    if(!runtime.qualified)
    {
        assert(status == ECU_CURRENT_MODEL_UNCALIBRATED && !estimate.output_valid);
        assert(monitor.fault_latched == (cycle == 4u));
    }
}

static void check_cycle(const ams_t *ams, unsigned cycle, unsigned tick)
{
    assert(ams->compact_electrical_sane && ams->compact_health_sane);
    assert(ams->pack_voltage_0p1v == 2199u);
    assert(ams->pack_current_0p1a == 70);
    assert(ams->usable_cell_count == 60u && ams->usable_temp_count == 96u);
    assert(ams->bms_ok == (cycle != 4u));
    cm200_t cm;
    replay_inverter(&cm, ams->pack_voltage_0p1v, tick);
    const bool drive_allowed = model_drive_allowed(ams) && cm200_allows_torque(&cm);
    assert(drive_allowed == (cycle == 2u || cycle == 3u));
    uint8_t command[ECU_CM200_DATALEN];
    if(drive_allowed)
        ecu_cm200_build_torque_packet(command, 50);
    else
        ecu_cm200_build_disable_packet(command);
    assert(ecu_cm200_packet_enabled(command) == drive_allowed);
    assert(ecu_cm200_packet_torque(command) == (drive_allowed ? 50 : 0));
    observe_current_shadow(ams, &cm, ecu_cm200_packet_torque(command), cycle, tick);
#if defined(DER26_STM32_SIL)
    if(drive_allowed)
        sil_mailbox.authority_mask |= 1u << (cycle - 1u);
#endif
    if(cycle == 3u)
    {
        check_commissioning_supply(ams, &cm, tick);
        check_interleaved_inverter(tick);
        cm200_t expired = cm;
        cm200_update_stale(&expired, tick + CM200_COMMAND_STALE_TIMEOUT_MS + 1u);
        assert(!cm200_allows_torque(&expired));
        const uint8_t fault[8] = {1};
        assert(cm200_parse_can_frame(&cm, CM200_FAULTS_CAN_ID, true, 8, fault, tick+1u));
        assert(cm200_has_immediate_fault(&cm) && !cm200_allows_torque(&cm));
        ams_t test = *ams;
        test.last_health_rx_tick = tick - AMS_STALE_TIMEOUT_MS;
        ams_update_stale(&test, tick);
        assert(model_drive_allowed(&test));
        ams_update_stale(&test, tick + 1u);
        assert(!model_drive_allowed(&test));
        test = *ams;
        uint8_t health[8] = {0,0,0,0,0,0,59,96};
        assert(ams_parse_can_frame(&test, 0x683, true, 8, health, tick));
        assert(!model_drive_allowed(&test));
        health[6] = 60;
        health[7] = 95;
        assert(ams_parse_can_frame(&test, 0x683, true, 8, health, tick));
        assert(!model_drive_allowed(&test));
        health[7] = 96;
        assert(ams_parse_can_frame(&test, 0x683, true, 8, health, tick));
        assert(model_drive_allowed(&test));
        assert(!ams_parse_can_frame(&test, 0x683, true, 7, health, tick));
        assert(!model_drive_allowed(&test));
        ams_t timeout = *ams;
        ams_update_stale(&timeout, tick + AMS_COMPACT_STATUS_TIMEOUT_MS + 1u);
        assert(timeout.stale && !model_drive_allowed(&timeout));
    }
}

#if defined(DER26_STM32_SIL)
int main(void)
{
    const uint32_t count = sil_mailbox.frame_count;
    assert(count > 0u && count <= SIL_FRAME_CAPACITY);

    ams_t ams;
    ams_init(&ams);
    /* Drop one whole required stream at a time. Test every prefix,
     * including the gap between RX interrupts within a generation. */
    for(unsigned missing = 0x680u; missing <= 0x687u; ++missing)
    {
        ams_t partial;
        ams_init(&partial);
        unsigned dropped = 0;
        for(uint32_t i = 0; i < count; ++i)
        {
            const sil_can_frame_t f = sil_mailbox.frames[i];
            if(f.id == missing) { ++dropped; continue; }
            (void)ams_parse_can_frame(&partial, f.id, true, sizeof f.data, f.data, f.tick_ms);
            ams_update_stale(&partial, f.tick_ms);
            assert(!model_drive_allowed(&partial));
        }
        assert(dropped == 4u);
    }
    uint32_t previous_tick = 0u;
    unsigned cycle = 0u;
    for(uint32_t i = 0u; i < count; ++i)
    {
        const sil_can_frame_t frame = sil_mailbox.frames[i];
        if(frame.tick_ms != previous_tick)
        {
            if(cycle != 0u)
            {
                check_cycle(&ams, cycle, previous_tick);
                assert(frame.tick_ms == previous_tick + 100u);
            }
            assert(cycle < 4u);
            ++cycle;
        }
        assert(ams_parse_can_frame(&ams, frame.id, true, sizeof(frame.data), frame.data, frame.tick_ms));
        previous_tick = frame.tick_ms;
    }
    assert(cycle == 4u);
    check_cycle(&ams, cycle, previous_tick);
    return 0;
}
#else
int main(int argc, char **argv)
{
    if(argc > 2)
    {
        fprintf(stderr, "Usage: ecu_wheels_up_sil [AMS mailbox capture]\n");
        return 2;
    }
    FILE *capture = argc == 2 ? fopen(argv[1], "r") : stdin;
    if(capture == NULL)
    {
        perror(argv[1]);
        return 2;
    }

    ams_t ams;
    ams_init(&ams);
    unsigned tick, previous_tick = 0u, cycle = 0u, id, bytes[8];
    int fields;
    while((fields = fscanf(capture, "%u %x %x %x %x %x %x %x %x %x",
                           &tick, &id, &bytes[0], &bytes[1], &bytes[2],
                           &bytes[3], &bytes[4], &bytes[5], &bytes[6], &bytes[7])) == 10)
    {
        if(tick != previous_tick)
        {
            if(cycle != 0u)
            {
                check_cycle(&ams, cycle, previous_tick);
                assert(tick == previous_tick + 100u);
            }
            ++cycle;
        }
        uint8_t data[8];
        for(unsigned i = 0; i < 8u; ++i)
        {
            assert(bytes[i] <= 0xffu);
            data[i] = (uint8_t)bytes[i];
        }
        assert(ams_parse_can_frame(&ams, id, true, sizeof(data), data, tick));
        previous_tick = tick;
    }
    if(capture != stdin)
        fclose(capture);
    assert(fields == EOF && cycle == 4u);
    check_cycle(&ams, cycle, previous_tick);
    puts("PASS 60S AMS/ECU SIL: pack and Hall sign, two-bundle qualification, CAN timeout and IMD fail-zero");
}
#endif
