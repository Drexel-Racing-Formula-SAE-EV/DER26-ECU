/*
 * ams_chip_reset_test.c
 * Author: Mahad Faisal* (2026)
 *
 * 0x6C2 cell-chip resets: new, missing (older AMS) and stopped.
 */
#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "drivers/ams_link/ams.h"

/* The AMS packs these same bytes in AMS/host_tests/unit/cell_info_test.c.
 * Change both together. */
static const uint8_t none[8] = { 0, 0, 0, 0, 0, 0, 0, 0 };
static const uint8_t quiet[8] = { 0x07, 0x04, 0x04, 0x01, 0x04, 0x06, 0x01, 0x00 };
static const uint8_t running[8] = { 0x08, 0x09, 0x03, 0xFF, 0xFF, 0x06, 0x02, 0x00 };

int main(void)
{
    static ams_t dev;
    static ams_t before;

    /* Older AMS: never a zero. */
    ams_init(&dev);
    ams_chip_reset_t r = ams_chip_reset(&dev, 100000u);
    assert(r.sequence == -1 && r.quiet_count == -1 && r.full_count == -1);
    assert(ams_chip_reset(NULL, 0u).sequence == -1);
    assert(ams_is_known_can_id(0x6C2u) && !ams_is_logger_can_id(0x6C2u));

    before = dev;
    assert(ams_parse_can_frame(&dev, 0x6C2u, true, 8u, none, 5000u));
    r = ams_chip_reset(&dev, 5000u);
    assert(r.sequence == 0 && r.chip_mask == 0 && r.full == -1 && r.duration_ms == -1);
    assert(r.quiet_count == 0 && r.full_count == 0);

    assert(ams_parse_can_frame(&dev, 0x6C2u, true, 8u, quiet, 6000u));
    r = ams_chip_reset(&dev, 6000u + AMS_CELL_INFO_TIMEOUT_MS);
    assert(r.sequence == 7 && r.chip_mask == 4 && r.full == 0 && r.bms_dropped == 0);
    assert(r.duration_ms == 260 && r.quiet_count == 6 && r.full_count == 1);
    assert(ams_chip_reset(&dev, 6001u + AMS_CELL_INFO_TIMEOUT_MS).sequence == -1);

    assert(ams_parse_can_frame(&dev, 0x6C2u, true, 8u, running, 7000u));
    r = ams_chip_reset(&dev, 7000u);
    assert(r.chip_mask == 9 && r.full == 1 && r.bms_dropped == 1 && r.duration_ms == -1);

    /* Nothing else in the AMS state moves, so it can't touch torque. */
    memcpy(before.chip_reset, dev.chip_reset, sizeof(before.chip_reset));
    before.chip_reset_rx_count = dev.chip_reset_rx_count;
    before.last_chip_reset_rx_tick = dev.last_chip_reset_rx_tick;
    assert(memcmp(&before, &dev, sizeof(dev)) == 0);
    assert(!ams_allows_torque(&dev));
    assert(!ams_parse_can_frame(&dev, 0x6C2u, true, 4u, quiet, 7000u));

    puts("PASS 0x6C2 cell-chip resets: new, missing and stopped");
    return 0;
}
