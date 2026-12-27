/*
 * ecu_event_log.h - start and end of every fault, warning and relaxed check.
 * Author: Mahad Faisal* (2026)
 *
 * Information only: reads the state of the other tasks, changes nothing. The error
 * task samples at 100 Hz; the logger writes the rows to EVT###.CSV. Also keeps what
 * the AMS reports for the log: 0x6C3 what blocks BMS_OK, 0x6C4 noise counters,
 * 0x6C5 its last crash, 0x6C6 supplies and chip temperatures.
 */
#ifndef ECU_EVENT_LOG_H
#define ECU_EVENT_LOG_H
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app/app.h"
#include "app/logging/ecu_pin_log.h"
#include "logic/faults/crash_log.h"

typedef enum
{
    ECU_EVENT_START,
    ECU_EVENT_END,
    ECU_EVENT_ACTIVE,       /* still going on when a new log file starts */
} ecu_event_edge_t;

typedef struct
{
    uint32_t ms;
    uint32_t duration_ms;
    int32_t value;
    uint8_t id;
    uint8_t edge;           /* ecu_event_edge_t */
    uint32_t shortest_us;   /* fault input pins only, ecu_pin_burst_t */
    uint16_t first_us;
    bool capped;
    bool shut_down;         /* would have shut the car down without the changes */
} ecu_event_row_t;

/* Counts since start, from the AMS's 0x6C4 frames. */
typedef struct
{
    uint32_t frames, bus_off, bad_reply[4], spi_error, bad_current;
} ecu_ams_noise_t;

/* From 0x6C6. Pages 0 to 3: the cell chips, page 4: the AMS processor. */
#define ECU_AMS_CELL_CHIPS 4u
typedef struct
{
    bool valid;
    int32_t supply_mv, temp_deci_c;
    int32_t last;               /* cell chip: digital supply, processor: supply dips */
} ecu_ams_supply_t;

void ecu_event_log_init(void);
void ecu_event_log_sample(const app_data_t *app, uint32_t stuck_tasks, uint32_t now_ms);
/* A burst of edges on a fault input. Error task. */
void ecu_event_log_pin(ecu_pin_t pin, const ecu_pin_burst_t *burst);
/* Oldest row not yet written; ecu_event_log_done() drops it. */
bool ecu_event_log_next(ecu_event_row_t *out);
void ecu_event_log_done(void);
/* logger_guard.c: the logger lost its memory and goes on with the rows it had not written. */
void ecu_event_log_taken_up(void);
uint32_t ecu_event_log_lost(void);
/* The newest rows again, for a laptop that asks (app/values_table.c), also when the logger has
 * written them: the numbers that are there, and one of them. Any task. */
void ecu_event_log_range(uint32_t *first, uint32_t *next);
bool ecu_event_log_read(uint32_t number, ecu_event_row_t *out);
rtos_queue_t ecu_event_log_queue(void);
/* The last rows before the last reset, oldest first. Returns how many there are. */
#define ECU_EVENTS_KEPT 16u
uint8_t ecu_event_log_before(uint8_t i, ecu_event_row_t *out);
/* A new file starts: repeat what is going on. */
void ecu_event_log_repeat_active(void);
const char *ecu_event_name(uint8_t id);
uint8_t ecu_event_count(void);
/* Text for the detail column, no commas. */
void ecu_event_detail(const ecu_event_row_t *row, char *out, size_t size);

/* Every frame, from the CAN receive interrupt. */
void ecu_event_log_can_isr(uint32_t id, const uint8_t data[8], uint32_t now_ms);
ecu_ams_noise_t ecu_event_log_noise(void);
/* Not valid: not known, or the AMS does not send 0x6C6. */
ecu_ams_supply_t ecu_event_log_supply(uint8_t page, uint32_t now_ms);
/* chip_reset_t of the AMS's last start. */
uint8_t ecu_event_log_ams_reset(void);
/* From 0x6C4. The last setup register of the AMS that changed, 0: none; and its
 * reg_brownout_code(). */
uint8_t ecu_event_log_ams_register(void);
uint8_t ecu_event_log_ams_brownout(void);
/* Built with AMS_TEST_RELAXED: 1, without: 0, not known: -1. */
int32_t ecu_event_log_ams_relaxed(void);
const char *ecu_ams_register_name(uint8_t number);
/* -1: the AMS does not send 0x6C3. */
int32_t ecu_event_log_blockers(uint32_t now_ms);
int32_t ecu_event_log_limit_reason(uint32_t now_ms);
/* The AMS's last crash. Returns how many there were since the start. */
uint32_t ecu_event_log_ams_crash(crash_record_t *out, crash_calls_t *calls);
#endif
