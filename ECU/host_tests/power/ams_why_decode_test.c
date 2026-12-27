/* Decode of existing AMS logger frames used by the ECU `ams why` command.
 * Author: Mahad Faisal* (2026) */
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "drivers/ams_link/ams.h"

int main(void)
{
    ams_t a;
    memset(&a, 0, sizeof(a));
    ams_init(&a);
    const uint8_t hb[8] = {1u, 7u, 1u /* START */, 0x04u /* IMD OK */,
                           0x05u /* V + T valid, I not */, 0x02u /* I sensor fault */, 0u, 0u};
    const uint8_t rs[8] = {0u, 0u, 4u, 0u, 0u, 2u, 0u, 1u};
    uint8_t sf[8] = {0}; sf[7] = 0x20u;            /* task heartbeat fault */
    uint8_t wd[8] = {0}; wd[0] = 0x02u;            /* IWDG started */
    uint8_t ad[8] = {0}; ad[6] = 0x01u; ad[7] = 0x10u; /* diag fault, smb ready */

    assert(ams_parse_can_frame(&a, AMS_LOGGER_CAN_ID_HEARTBEAT, true, 8u, hb, 1000u));
    assert(ams_parse_can_frame(&a, AMS_DIAG_CAN_ID_FAULT_REASONS, true, 8u, rs, 1001u));
    assert(ams_parse_can_frame(&a, AMS_DIAG_CAN_ID_SAFETY, true, 8u, sf, 1002u));
    assert(ams_parse_can_frame(&a, AMS_DIAG_CAN_ID_WATCHDOG, true, 8u, wd, 1003u));
    assert(ams_parse_can_frame(&a, AMS_DIAG_CAN_ID_ADBMS, true, 8u, ad, 1004u));

    assert(a.diag_seen_mask == 0x1Fu);
    assert(a.diag_state == 1u && a.diag_hb_flags == 0x04u);
    assert(a.diag_valid_flags == 0x05u && a.diag_current_flags == 0x02u);
    assert(a.diag_reasons[2] == 4u && a.diag_reasons[5] == 2u && a.diag_reasons[7] == 1u);
    assert(a.diag_safety_flags == 0x20u && a.diag_watchdog_flags == 0x02u);
    assert(a.diag_adbms_flags == 0x01u && a.diag_adbms_state == 0x10u);
    assert(a.diag_hb_rx_tick == 1000u);

    /* Diagnostics never grant torque. */
    assert(!ams_allows_torque(&a));
    puts("PASS ams why decode");
    return 0;
}
