/*
 * ecu_rtos_log.h - late cycles, interrupts, mutexes and queues of the ECU, for the raw log.
 * Author: Mahad Faisal* (2026)
 */
#ifndef ECU_RTOS_LOG_H
#define ECU_RTOS_LOG_H
#include <stdbool.h>
#include <stdint.h>

#include "app/app.h"

/* rtos_page_encode() pages, the form of the AMS's 0x6CA. On the bus only with ECU_PI_BROADCAST. */
#define ECU_RTOS_LOG_ID 0x6F4u

/* The tasks in the order of Tools/logs/decode_can_log.py. */
#define ECU_LOG_TASKS 12u
void ecu_rtos_log_tasks(const app_data_t *app, TaskHandle_t out[ECU_LOG_TASKS]);
/* Once per pass of the logger. True: the next page is in payload; each about once a second. */
bool ecu_rtos_log_next(const app_data_t *app, const rtos_queue_t *raw_log, uint32_t now_ms, uint8_t payload[8]);
#endif
