/* ecu_pedal_event.h - when to send a torque command before the 10 ms cycle.
 * Author: Mahad Faisal* (2026) */
#ifndef ECU_PEDAL_EVENT_H
#define ECU_PEDAL_EVENT_H
#include <stdbool.h>
#include <stdint.h>

#define ECU_PEDAL_SAMPLE_MS          2u
#define ECU_PEDAL_EVENT_PERCENT      2   /* above ADC noise after averaging */
#define ECU_PEDAL_EVENT_SPACING_MS   4u  /* between two early commands */

typedef struct
{
    int commanded_percent;   /* pedal position of the last full cycle */
    bool torque_active;      /* that cycle was allowed to command torque */
    bool was_event;          /* that cycle was itself started early */
} ecu_pedal_event_t;

/* elapsed_ms: since the last full cycle started. */
bool ecu_pedal_event(const ecu_pedal_event_t *last, int percent,
                     bool torque_allowed, uint32_t elapsed_ms);
/* Slew step for the real time since the previous cycle (never more than 10 ms). */
uint16_t ecu_pedal_slew_step(uint16_t step_per_10ms, uint32_t elapsed_ms);
#endif
