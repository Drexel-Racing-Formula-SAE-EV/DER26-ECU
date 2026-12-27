/* ams_topology_test.c. Author: Mahad Faisal* (2026) */
#include "drivers/ams_link/ams.h"

#include <assert.h>
#include <stdio.h>

static void check_electrical(ams_t *ams)
{
    /* Recorded cell bounds 3656..3668 mV. The pack field uses 0.1 V. */
    const uint8_t packet_60s[8] = {0x08, 0x97, 0, 0, 0x0e, 0x48, 0x0e, 0x54};
    const uint8_t packet_75s[8] = {0x0a, 0xba, 0, 0, 0x0e, 0x48, 0x0e, 0x54};

    assert(ams_parse_can_frame(ams, AMS_ECU_ELECTRICAL_CANBUS_ID,
                               true, 8, packet_60s, 100));
    assert(ams->compact_electrical_valid);
    assert(ams->compact_electrical_sane == (NSEGS == 4u));
    assert(ams_parse_can_frame(ams, AMS_ECU_ELECTRICAL_CANBUS_ID,
                               true, 8, packet_75s, 101));
    assert(ams->compact_electrical_sane == (NSEGS == 5u));
}

static void check_health_and_detail(ams_t *ams)
{
    const uint8_t health_60s[8] = {3, 14, 0, 0, 3, 23, 60, 96};
    const uint8_t health_75s[8] = {4, 14, 0, 0, 4, 23, 75, 120};
    assert(ams_parse_can_frame(ams, AMS_ECU_HEALTH_CANBUS_ID,
                               true, 8, health_60s, 102));
    assert(ams->compact_health_sane);
    assert(ams_parse_can_frame(ams, AMS_ECU_HEALTH_CANBUS_ID,
                               true, 8, health_75s, 103));
    assert(ams->compact_health_sane == (NSEGS == 5u));

    for(uint8_t phase = 0; phase < NSEGS; ++phase)
    {
        const uint8_t meta[8] = {AMS_LOGGER_SNAPSHOT_VERSION_V4, 1, phase, NSEGS};
        uint8_t fragment[8] = {(uint8_t)((1u << AMS_LOGGER_PHASE_BITS) | phase)};
        assert(ams_parse_can_frame(ams, AMS_LOGGER_CAN_ID_SNAPSHOT_META,
                                   true, 8, meta, 110));
        for(uint8_t cell = 0; cell < NVOLTS; cell += 3)
        {
            fragment[1] = cell;
            assert(ams_parse_can_frame(ams, AMS_LOGGER_CAN_ID_CELL_DETAIL,
                                       true, 8, fragment, 110));
        }
        for(uint8_t temp = 0; temp < NTEMPS; temp += 3)
        {
            fragment[1] = temp;
            assert(ams_parse_can_frame(ams, AMS_LOGGER_CAN_ID_TEMP_DETAIL,
                                       true, 8, fragment, 110));
        }
        assert(ams->logger_snapshot_complete == (phase + 1u == NSEGS));
    }
}

int main(void)
{
    ams_t ams;
    ams_init(&ams);
    /* 0x68B nominal DHAB has a physical sample but no calibration record. */
    uint8_t diag[8] = {1, 1, 1, 1, 0, 42, 0, 5};
    assert(ams_parse_can_frame(&ams, AMS_ECU_CURRENT_DIAG_CANBUS_ID,
                               true, 8, diag, 90));
    assert(ams.current_diag_sane && ams.current_quality == 1u);
    assert(ams.current_physical_sample_tick == 85u);
    assert(!ams_allows_torque(&ams));
    diag[0] = 2;
    assert(ams_parse_can_frame(&ams, AMS_ECU_CURRENT_DIAG_CANBUS_ID,
                               true, 8, diag, 91));
    assert(!ams.current_diag_sane);
    check_electrical(&ams);
    check_health_and_detail(&ams);
    assert(!ams_allows_torque(&ams));
    printf("PASS ECU AMS %u-segment electrical bounds, health and V4 detail\n",
           (unsigned)NSEGS);
    return 0;
}
