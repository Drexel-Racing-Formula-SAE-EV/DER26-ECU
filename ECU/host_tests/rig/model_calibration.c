/* The calibration of the torque clamp test, for RIG_BUILD=model. Author: Mahad Faisal* (2026) */
#define main unused_torque_clamp_main
#include "../power/torque_clamp_test.c"
#undef main

const ecu_pack_current_calibration_t *rig_calibration(void)
{
    static ecu_pack_current_calibration_t cal;
    cal = calibration();
    /* The transients of that test need more charge current than the AMS of the rig allows. */
    for(uint16_t i = 0u; i < cal.transition_cell_count; i++)
    {
        ecu_current_interval_t *a = &cal.transition_cells[i].regions[0].absolute_pack_current_a;
        a->min_a = -1.0f;
        if(a->max_a > 70.0f) a->max_a = 70.0f;
    }
    cal.crc32 = ecu_pack_current_calibration_crc32(&cal);
    return &cal;
}
