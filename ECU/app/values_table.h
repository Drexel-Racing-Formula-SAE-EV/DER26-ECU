/*
 * values_table.h - the ECU values that a laptop can read over CAN: shared/values/values.h, `der list`.
 * Author: Mahad Faisal* (2026)
 *
 * Also the lists of events and the last crash. Read only, and the ECU sends nothing unless a laptop asks. A request comes in through the second
 * receive buffer of the chip (FIFO1), whose overflow is no fault, and waits in canbus_t until the gap after
 * a torque command: at most one reply in each, and none after a late command. A lost reply is not
 * sent again and is no CAN error.
 */
#ifndef VALUES_TABLE_H
#define VALUES_TABLE_H
#include <stdbool.h>
#include <stdint.h>

#include "app/app.h"
#include "shared/values/values.h"

/* What a bench build can hold at a value, der_held(). */
enum { ECU_HOLD_COOLANT_IN, ECU_HOLD_COOLANT_OUT, ECU_HOLD_PUMP, ECU_HOLDS };

extern der_values_t ecu_values;

/* CAN task, in the gap after a torque command. */
void ecu_values_answer(canbus_t *canbus, uint32_t now_ms, bool on_time);
#endif
