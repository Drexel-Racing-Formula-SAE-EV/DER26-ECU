/*
 * sensor.h
 * Author: Mahad Faisal* (2026)
 *
 * Analog sensors, one row of the table in sensor.c for each. A reading is always a
 * value and a state. What a bad reading means, and how long it may last, is decided
 * by the task that asks: nothing here knows about faults or time.
 *
 * A new sensor needs a name below and a row in sensor.c.
 */
#ifndef SENSOR_H
#define SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#include "stm32f7xx_hal.h"

typedef enum { SENSOR_COOLANT_PRESSURE, SENSOR_COOLANT_IN, SENSOR_COOLANT_OUT, SENSOR_COUNT } sensor_id_t;

typedef enum
{
    SENSOR_NOT_FITTED = 0,
    SENSOR_NO_READING,      /* the converter gave none */
    SENSOR_TOO_LOW,         /* the voltage, as with a wire to ground */
    SENSOR_TOO_HIGH,        /* the voltage, as with an open wire */
    SENSOR_OK,
} sensor_state_t;

typedef struct
{
    sensor_state_t state;
    float value;            /* in the unit of the row, NAN if too low or too high. Only good with SENSOR_OK */
    uint16_t count;         /* what the converter gave last */
} sensor_reading_t;

typedef enum { SENSOR_VOLTS, SENSOR_THERMISTOR } sensor_kind_t;

typedef struct
{
    const char *name;
    const char *unit;
    bool fitted;
    uint8_t channel;                /* of the converter */
    uint16_t low, high;             /* counts that are possible, both included */
    sensor_kind_t kind;
    /* SENSOR_VOLTS: divider, volts at 0, units per volt, highest value.
     * SENSOR_THERMISTOR: pull-up in ohm, Steinhart-Hart A, B, C. The value is in C. */
    float a, b, c, d;
} sensor_t;

extern const sensor_t sensor_table[SENSOR_COUNT];

/* One conversion. The caller holds the lock of the converter. */
void sensor_read(sensor_id_t id, ADC_HandleTypeDef *adc, sensor_reading_t *reading);
/* Only the scaling: what this count means. */
void sensor_convert(sensor_id_t id, uint16_t count, sensor_reading_t *reading);

#endif
