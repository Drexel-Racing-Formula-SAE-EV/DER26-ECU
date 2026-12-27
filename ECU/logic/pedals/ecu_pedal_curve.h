/* ecu_pedal_curve.h. Author: Mahad Faisal* (2026) */
#ifndef ECU_PEDAL_CURVE_H
#define ECU_PEDAL_CURVE_H

#include <stdbool.h>
#include <stdint.h>

/* pedal_pct is the validated 0..100 pedal position; ceiling is nonnegative. */
static inline int16_t ecu_pedal_torque_request(uint8_t pedal_pct,
                                              int16_t ceiling_0p1nm,
                                              bool squared)
{
    const int32_t linear_numerator = (int32_t)pedal_pct * ceiling_0p1nm;
    return (int16_t)(squared ? (linear_numerator * pedal_pct) / 10000 :
                              linear_numerator / 100);
}

#endif
