/*
 * sensor.c
 * Author: Mahad Faisal* (2026)
 */
#include "drivers/sensors/sensor.h"

#include <math.h>
#include <stddef.h>

#include "board/stm32f767.h"
#include "config/ecu_config.h"

#define FITTED ECU_COOLANT_TEMP_PRESSURE_SENSORS_INSTALLED

/* SEN-04-5 thermistors: fit through the published points 100 F = 500 ohm, 200 F = 75 ohm
 * and 300 F = 19 ohm, not calibrated in a bath yet. 68 to 3815 counts are 155 to -25 C.
 * Pressure sensor: 0.5 to 4.5 V are 0 to 100 psi, behind a 2/3 divider. 290 to 3846
 * counts are 0.35 to 4.65 V. */
const sensor_t sensor_table[SENSOR_COUNT] =
{
    /*                          name                unit   fitted  ch  low  high  kind                a      b               c               d */
    [SENSOR_COOLANT_PRESSURE] = {"coolant pressure", "psi", FITTED, 7,  290, 3846, SENSOR_VOLTS,      1.5f,    0.5f,           25.0f,          100.0f},
    [SENSOR_COOLANT_IN]       = {"coolant in",       "C",   FITTED, 15, 68,  3815, SENSOR_THERMISTOR, 1000.0f, 1.58954030e-3f, 2.65781670e-4f, -1.04527165e-7f},
    [SENSOR_COOLANT_OUT]      = {"coolant out",      "C",   FITTED, 14, 68,  3815, SENSOR_THERMISTOR, 1000.0f, 1.58954030e-3f, 2.65781670e-4f, -1.04527165e-7f},
};

static float scale(const sensor_t *s, float count)
{
    if(s->kind == SENSOR_THERMISTOR)
    {
        const float log_r = logf(s->a * count / (4095.0f - count));
        return (1.0f / (s->b + (s->c * log_r) + (s->d * log_r * log_r * log_r))) - 273.15f;
    }
    const float value = s->c * ((((count * 3.3f) / 4095.0f) * s->a) - s->b);
    return (value < 0.0f) ? 0.0f : ((value > s->d) ? s->d : value);
}

void sensor_convert(sensor_id_t id, uint16_t count, sensor_reading_t *reading)
{
    const sensor_t *s = &sensor_table[id];
    reading->count = count;
    reading->state = (count < s->low) ? SENSOR_TOO_LOW :
                     ((count > s->high) ? SENSOR_TOO_HIGH : SENSOR_OK);
    reading->value = (reading->state == SENSOR_OK) ? scale(s, (float)count) : NAN;
}

void sensor_read(sensor_id_t id, ADC_HandleTypeDef *adc, sensor_reading_t *reading)
{
    const sensor_t *s = &sensor_table[id];
    if(!s->fitted)
    {
        *reading = (sensor_reading_t){ .state = SENSOR_NOT_FITTED };
        return;
    }
    const bool read_ok = (stm32f767_adc_switch_channel(adc, s->channel) == HAL_OK) &&
                         (stm32f767_adc_read_checked(adc, &reading->count) == HAL_OK);
    sensor_convert(id, reading->count, reading);
    if(!read_ok) reading->state = SENSOR_NO_READING;
}
