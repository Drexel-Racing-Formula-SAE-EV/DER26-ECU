/*
 * i2c2_bus.h - frees I2C2 (accelerometer) when a chip holds it.
 * Author: Mahad Faisal* (2026)
 *
 * A noise pulse on the clock can leave the accelerometer in the middle of a byte.
 * It then holds the data line low and every later read fails until power-off.
 */
#ifndef I2C2_BUS_H
#define I2C2_BUS_H
#include <stdbool.h>
#include "main.h"

/* After a failed read. False: the bus is not stuck, or it could not be freed.
 * True: it was, and the accelerometer has to be set up again. Takes under 1 ms. */
bool i2c2_bus_free(I2C_HandleTypeDef *hi2c);
#endif
