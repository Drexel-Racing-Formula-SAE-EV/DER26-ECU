/*
 * ams_cell_info_test.c
 * Author: Mahad Faisal* (2026)
 *
 * 0x6C1 cell information: new, missing (older AMS) and stopped.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "drivers/ams_link/ams.h"

/* The AMS packs these same bytes in AMS/host_tests/unit/cell_info_test.c.
 * Change both together. */
static const uint8_t golden_full[8] =
    { 0x0F, 0x2A, 0x03, 0x02, 0x02, 0x3D, 0x27, 0x1E };
static const uint8_t golden_unknown[8] =
    { 0x00, 0x2B, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

static void expect_unknown(ams_cell_info_t info)
{
    assert(info.chip_resets == -1 && info.chain_restarts == -1);
    assert(info.weak_charge_0p1pct == -1 && info.weak_segment == -1);
    assert(info.weak_cell == -1 && info.weak_held == -1);
    assert(info.parallel_warning == -1 && info.parallel_segment == -1);
    assert(info.parallel_cell == -1);
}

int main(void)
{
    static ams_t dev;
    static ams_t before;
    uint8_t d[8];

    /* Older AMS: the frame never comes. Never a zero. */
    ams_init(&dev);
    expect_unknown(ams_cell_info(&dev, 0u));
    expect_unknown(ams_cell_info(&dev, 100000u));
    expect_unknown(ams_cell_info(NULL, 0u));

    /* Filter bank 7 passes 0x680..0x6FF. */
    assert(ams_is_known_can_id(AMS_ECU_CELL_INFO_CANBUS_ID));
    assert((AMS_ECU_CELL_INFO_CANBUS_ID & 0x780u) == 0x680u);
    assert(!ams_is_logger_can_id(AMS_ECU_CELL_INFO_CANBUS_ID));

    before = dev;
    assert(ams_parse_can_frame(&dev, 0x6C1u, true, 8u, golden_full, 5000u));
    ams_cell_info_t info = ams_cell_info(&dev, 5000u + AMS_CELL_INFO_TIMEOUT_MS);
    assert(info.chip_resets == 3 && info.chain_restarts == 2);
    assert(info.weak_charge_0p1pct == 573 && info.weak_segment == 2);
    assert(info.weak_cell == 7 && info.weak_held == 0);
    assert(info.parallel_warning == 1 && info.parallel_segment == 1);
    assert(info.parallel_cell == 14);

    /* Stopped: the last values are not shown any more. */
    expect_unknown(ams_cell_info(&dev, 5001u + AMS_CELL_INFO_TIMEOUT_MS));

    /* Nothing else in the AMS state moves, so it can't touch torque. */
    memcpy(before.cell_info, dev.cell_info, sizeof(before.cell_info));
    before.cell_info_rx_count = dev.cell_info_rx_count;
    before.last_cell_info_rx_tick = dev.last_cell_info_rx_tick;
    assert(memcmp(&before, &dev, sizeof(dev)) == 0);
    assert(!ams_allows_torque(&dev));

    /* The AMS runs but knows none of the values yet. */
    assert(ams_parse_can_frame(&dev, 0x6C1u, true, 8u, golden_unknown, 6000u));
    expect_unknown(ams_cell_info(&dev, 6000u));

    /* Each valid bit counts for its own field. Zero is a real count. */
    memcpy(d, golden_unknown, sizeof(d));
    d[0] = 0x01u; d[2] = 0u; d[3] = 0u;
    assert(ams_parse_can_frame(&dev, 0x6C1u, true, 8u, d, 6000u));
    info = ams_cell_info(&dev, 6000u);
    assert(info.chip_resets == 0 && info.chain_restarts == 0);
    assert(info.weak_charge_0p1pct == -1 && info.parallel_warning == -1);
    d[0] = 0x1Au; d[4] = 0u; d[5] = 0u; d[6] = 0x3Eu;
    assert(ams_parse_can_frame(&dev, 0x6C1u, true, 8u, d, 6000u));
    info = ams_cell_info(&dev, 6000u);
    assert(info.chip_resets == -1 && info.parallel_warning == 0);
    assert(info.parallel_segment == -1 && info.weak_charge_0p1pct == 0);
    assert(info.weak_segment == 3 && info.weak_cell == 14 && info.weak_held == 1);

    /* A charge over 100 % or a short frame is not used. */
    d[4] = 0x03u; d[5] = 0xE9u;
    assert(ams_parse_can_frame(&dev, 0x6C1u, true, 8u, d, 6000u));
    assert(ams_cell_info(&dev, 6000u).weak_charge_0p1pct == -1);
    assert(!ams_parse_can_frame(&dev, 0x6C1u, true, 4u, d, 6000u));

    puts("PASS 0x6C1 cell information: new, missing and stopped");
    return 0;
}
