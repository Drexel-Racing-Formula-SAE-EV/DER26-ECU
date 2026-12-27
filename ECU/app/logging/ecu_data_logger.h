/*
 * ecu_data_logger.h
 * Non-safety SD/CAN logger for DER26 ECU bench and vehicle data capture.
 * Author: Mahad Faisal* (2026)
 */
#ifndef INC_EXT_DRIVERS_ECU_DATA_LOGGER_H_
#define INC_EXT_DRIVERS_ECU_DATA_LOGGER_H_

#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "config/ecu_config.h"
#include "shared/log/run_stats.h"

typedef struct
{
    bool enabled;
    bool active;
    bool raw_enabled;
    bool files_open;
    bool auto_start;
    uint16_t session_index;
    uint16_t rate_hz;
    uint32_t start_tick;
    uint32_t decoded_rows;
    uint32_t raw_records;
    uint32_t event_rows;
    uint32_t raw_dropped;
    uint32_t raw_high_water;
    uint32_t write_errors;
    uint32_t auto_stop_count;
    uint32_t sync_count;
    uint32_t last_sync_tick;
    uint32_t last_write_tick;
    uint32_t last_good_tick;    /* all files on the card without an error */
    uint32_t last_error;
    uint16_t ring_used;
} ecu_data_logger_diag_t;

void ecu_data_logger_init(void);
TaskHandle_t ecu_data_logger_task_start(void *app_data);
/* The CAN receive task, or another one with interrupts off. now_ms: when it arrived. */
void ecu_data_logger_can_rx(uint32_t id,
                            bool is_standard,
                            bool is_remote,
                            uint8_t dlc,
                            const uint8_t data[8],
                            bool known_ams,
                            bool known_cm200,
                            bool parsed,
                            uint32_t now_ms);
/* Any task: a frame of the ECU's own, only for the raw log, with the time it belongs to. */
void ecu_data_logger_own(uint32_t id, const uint8_t data[8], uint32_t ms);
void ecu_data_logger_get_diag(ecu_data_logger_diag_t *out);
/* For log_feed.c. */
rtos_queue_t ecu_data_logger_raw_queue(void);
uint32_t ecu_data_logger_timelines_saved(void);
bool ecu_data_logger_recording(void);
bool ecu_data_logger_request_start(void);
bool ecu_data_logger_request_stop(void);
bool ecu_data_logger_request_flush(void);
bool ecu_data_logger_request_new_session(void);
bool ecu_data_logger_set_rate(uint16_t hz);
void ecu_data_logger_set_raw(bool enabled);
void ecu_data_logger_mark(uint32_t marker);
#if ECU_LOGGER_CONTAINED
/* Bench test of logger_guard.h: at the next write to the card the logger does this. */
typedef enum
{
    LOGGER_CRASH_WRITE, LOGGER_CRASH_FIRMWARE_OK, LOGGER_CRASH_MTR_EN, LOGGER_CRASH_STACK,
    LOGGER_CRASH_SUSPEND, LOGGER_CRASH_DELETE, LOGGER_CRASH_HANG, LOGGER_CRASHES
} logger_crash_t;
bool ecu_data_logger_crash(logger_crash_t how);
#endif
/* False: no good write to the SD card for LOGGER_CARD_LATE_MS. Not a fault. */
bool ecu_data_logger_card_ok(uint32_t now_ms);

#endif
