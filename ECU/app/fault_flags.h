/*
 * fault_flags.h
 * Author: Mahad Faisal* (2026)
 *
 * The fault flags of app_data_t as one bit for each row of ecu_fault_table.h.
 * They are read as they were last published, so a fault takes effect in the same
 * cycle everywhere. `wanted`: only these flags are read. A constant, so nothing of
 * this is left in the fast code but the reads.
 */
#ifndef FAULT_FLAGS_H
#define FAULT_FLAGS_H

#include "app/app.h"
#include "logic/faults/ecu_fault_table.h"

#define FLAG(name, flag) ((((wanted) & ECU_FAULT_##name) != 0) && (flag) ? (uint32_t)ECU_FAULT_##name : 0u)

static inline __attribute__((always_inline)) uint32_t ecu_fault_flags(const app_data_t *d,
                                                                     const uint32_t wanted)
{
    return FLAG(HARD_FAULT, d->hard_fault) |
           FLAG(IMD, d->imd_fail) |
           FLAG(BMS, d->bms_fail) |
           FLAG(BSPD, d->bspd_fail) |
           FLAG(CM200_FAULT, d->cm200_fault) |
           FLAG(CM200_NOT_READY, !d->cm200_ready) |
           FLAG(AMS_HEALTH, d->ams_health_fault) |
           FLAG(AMS_NO_TORQUE, d->ams_fault) |
           FLAG(CAN, d->canbus_fault) |
           FLAG(CAN_RX, d->canbus_rx_fault) |
           FLAG(CAN_TX, d->canbus_tx_fault) |
           FLAG(CAN_HARDWARE, d->canbus_hw_fault) |
           FLAG(PEDAL, d->apps_fault) |
           FLAG(BRAKE, d->bse_fault) |
           FLAG(BRAKE_AND_PEDAL, d->bppc_fault) |
           FLAG(PACK_CURRENT, d->current_model_residual_fault) |
           FLAG(COOLANT, d->coolant_fault) |
           FLAG(TORQUE_LATE, d->torque_clamp_overrun_fault) |
           FLAG(TASK_STUCK, d->task_heartbeat_fault) |
           FLAG(STARTUP, d->startup_fault) |
           FLAG(CAN_NOT_STARTED, d->can_start_pending) |
           FLAG(CM200_FAULT_PIN, d->cascadia_error) |
           FLAG(CLI, d->cli_fault) |
           FLAG(ACCELEROMETER, d->acc_fault) |
           FLAG(DASHBOARD, d->dashboard_fault);
}
#undef FLAG

#endif
