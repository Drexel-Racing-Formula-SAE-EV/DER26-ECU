/*
 * ecu_pin_log.h - every edge of the four fault inputs, by pin interrupt.
 * Author: Mahad Faisal* (2026)
 *
 * For the log only. The error task still reads the pins every 10 ms and decides;
 * this catches pulses in between and shows which pin moved first. A pin may
 * interrupt ECU_PIN_EDGES_PER_CYCLE times in 10 ms, then it is off until the next
 * cycle, so noise cannot take the CPU.
 */
#ifndef ECU_PIN_LOG_H
#define ECU_PIN_LOG_H
#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    ECU_PIN_INVERTER = 0,
    ECU_PIN_IMD,
    ECU_PIN_BMS,
    ECU_PIN_BSPD,
    ECU_PIN_COUNT
} ecu_pin_t;

#define ECU_PIN_EDGES_PER_CYCLE 8u
#define ECU_PIN_QUIET_MS        100u    /* ends a burst */
#define ECU_PIN_BURST_MS        1000u   /* noise that goes on: one row a second */

typedef struct
{
    uint32_t first_ms;
    uint32_t last_ms;
    uint32_t edges;
    uint32_t shortest_us;   /* fault pulse, UINT32_MAX: none ended */
    uint16_t first_us;      /* of first_ms */
    bool capped;            /* there were more edges */
} ecu_pin_burst_t;

void ecu_pin_log_start(void);
/* Error task, every cycle. Calls ecu_event_log_pin() for a finished burst. */
void ecu_pin_log_poll(uint32_t now_ms);

/* The part without hardware. True: enough edges in this cycle. */
bool ecu_pin_log_edge(ecu_pin_t pin, bool fault, uint32_t ms, uint16_t us);
bool ecu_pin_log_take(ecu_pin_t pin, uint32_t now_ms, ecu_pin_burst_t *out);
#endif
