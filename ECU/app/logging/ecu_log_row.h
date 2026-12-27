/*
 * ecu_log_row.h
 * Author: Mahad Faisal* (2026)
 */
#ifndef ECU_LOG_ROW_H
#define ECU_LOG_ROW_H

#include <stddef.h>
#include <stdint.h>

#include "app/app.h"
#include "app/logging/log_feed.h"

extern const char ecu_log_row_header[];
/* The length of the row, 0 if it does not fit. */
size_t ecu_log_row(char *line, size_t size, const app_data_t *app, const log_feed_t *f,
                   uint32_t rows, uint32_t card_restarts, uint16_t lowered_seen[TORQUE_BY_COUNT]);

#endif
