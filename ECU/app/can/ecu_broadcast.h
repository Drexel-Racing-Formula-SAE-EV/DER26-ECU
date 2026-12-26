/*
 * ecu_broadcast.h - the ECU's own values on the CAN bus, for a logger that only listens.
 * Author: Mahad Faisal* (2026)
 *
 * Only in a build with ECU_PI_BROADCAST=1. The messages are 0x700 to 0x71F of can/messages.toml,
 * and 0x6F2 to 0x6F4, which otherwise are only in the raw log. They have the lowest priority on
 * the bus and go out in the gap after a torque command (canbus_send_after_torque()): a lost one
 * is not sent again and is no CAN error. Nothing in the car reads them.
 */
#ifndef ECU_BROADCAST_H
#define ECU_BROADCAST_H
#include <stdint.h>

#include "app/app.h"

/* From any task: a message that belongs to a moment, not to a rate. All calls are behind
 * if(ECU_PI_BROADCAST), so nothing of this file is in other builds. */
void ecu_broadcast_add(uint32_t id, const uint8_t payload[8]);
void ecu_broadcast_event(uint8_t number, uint8_t edge, uint32_t duration_ms, int32_t value);
void ecu_broadcast_register(uint8_t number, uint32_t value);

/* CAN task, last in the gap: as many messages as still fit. After a late command it only
 * collects the faults, since the next command can come at once. */
void ecu_broadcast_send(const app_data_t *app, canbus_t *canbus, uint32_t now_ms, bool on_time);
#endif
