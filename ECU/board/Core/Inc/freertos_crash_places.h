/* freertos_crash_places.h - where the scheduler keeps its data. Only with ECU_CRASH_DUMP.
 * Author: Mahad Faisal* (2026) */
#ifndef FREERTOS_CRASH_PLACES_H
#define FREERTOS_CRASH_PLACES_H
#include <stdint.h>

#define CRASH_PLACES_MAX 52u

typedef struct
{
    uint32_t address;
    uint32_t size;
} crash_place_t;

/* The stack of the running task, the lists, every task control block, and of the
 * waiting tasks the used part of the stack. Checks each address: the data may be
 * damaged. Returns the number of places. */
uint32_t freertos_crash_places(crash_place_t *out, uint32_t max);
#endif
