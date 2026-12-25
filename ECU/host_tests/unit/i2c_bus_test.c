/*
 * i2c_bus_test.c
 * Author: Mahad Faisal* (2026)
 *
 * A chip that stopped anywhere in a byte must let go of the bus.
 */
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>

#include "main.h"

#define I2C2_BUS_HOST_TEST
#define SDA_PIN 1u
#define SCL_PIN 2u
static bool sda = true, scl = true, stuck_busy, gpio;
static unsigned bits_left, clocks, restarts;     /* zeros the chip still wants to send */
static bool line_high(uint32_t pin) { return (pin == SDA_PIN) ? (sda && (bits_left == 0u)) : scl; }
static void line_set(uint32_t pin, bool high)
{
    if(pin == SDA_PIN) { sda = high; return; }
    if(scl && !high) { assert(gpio); clocks++; if((bits_left != 0u) && (bits_left != 99u)) bits_left--; }
    scl = high;
}
static bool busy(const I2C_HandleTypeDef *h) { (void)h; return stuck_busy; }
static void wait_half_bit(void) { }
static void take_pins(bool on) { gpio = on; }
static void restart(I2C_HandleTypeDef *h) { (void)h; stuck_busy = false; restarts++; }

#include "../../board/i2c2_bus.c"

int main(void)
{
    I2C_HandleTypeDef h = {0};
    assert(!i2c2_bus_free(&h) && restarts == 0u && clocks == 0u);   /* nothing wrong: untouched */
    for(unsigned n = 1u; n <= 9u; n++)
    {
        bits_left = n; clocks = restarts = 0u; stuck_busy = true;
        assert(i2c2_bus_free(&h) && clocks == n && restarts == 1u && sda && scl && !gpio && !stuck_busy);
    }
    clocks = 0u; stuck_busy = true;                                 /* only the peripheral is stuck */
    assert(i2c2_bus_free(&h) && clocks == 0u);
    bits_left = 99u; clocks = 0u;                                   /* short to ground */
    assert(!i2c2_bus_free(&h) && clocks == 9u && !gpio);
    puts("PASS a stuck accelerometer bus is freed");
    return 0;
}
