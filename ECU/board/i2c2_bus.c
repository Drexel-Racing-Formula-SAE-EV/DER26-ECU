/* i2c2_bus.c - see i2c2_bus.h. Author: Mahad Faisal* (2026) */
#include "board/i2c2_bus.h"

#ifndef I2C2_BUS_HOST_TEST
#include "board/stm32f767.h"
#include "FreeRTOS.h"
#include "task.h"

#define SDA_PIN GPIO_PIN_0      /* PF0 */
#define SCL_PIN GPIO_PIN_1      /* PF1 */

static bool line_high(uint32_t pin) { return (GPIOF->IDR & pin) != 0u; }
/* Open drain: high only lets go of the line. */
static void line_set(uint32_t pin, bool high) { GPIOF->BSRR = high ? pin : (pin << 16u); }
static bool busy(const I2C_HandleTypeDef *hi2c) { return (hi2c->Instance->ISR & I2C_ISR_BUSY) != 0u; }

static void wait_half_bit(void)
{
    const uint32_t start = stm32f767_cycle_counter_read();
    while(stm32f767_cycles_to_us(stm32f767_cycle_counter_read() - start) < 5u)
    {
        if(!stm32f767_cycle_counter_available()) break;
    }
}

/* Both pins stay open drain, only who drives them changes. */
static void take_pins(bool gpio)
{
    const uint32_t mode = gpio ? 1u : 2u;
    taskENTER_CRITICAL();
    GPIOF->MODER = (GPIOF->MODER & ~0xFu) | mode | (mode << 2u);
    taskEXIT_CRITICAL();
}

/* Clears the state of the peripheral; its setup registers stay. */
static void restart(I2C_HandleTypeDef *hi2c)
{
    hi2c->Instance->CR1 &= ~I2C_CR1_PE;
    while((hi2c->Instance->CR1 & I2C_CR1_PE) != 0u)
    {
    }
    wait_half_bit();
    hi2c->Instance->CR1 |= I2C_CR1_PE;
    hi2c->State = HAL_I2C_STATE_READY;
    hi2c->Mode = HAL_I2C_MODE_NONE;
    hi2c->ErrorCode = HAL_I2C_ERROR_NONE;
    __HAL_UNLOCK(hi2c);
}
#endif

bool i2c2_bus_free(I2C_HandleTypeDef *hi2c)
{
    if(line_high(SDA_PIN) && !busy(hi2c))
    {
        return false;
    }
    line_set(SDA_PIN, true);
    line_set(SCL_PIN, true);
    take_pins(true);
    /* The chip lets go of the data line after the bits it still has to send. */
    for(uint32_t i = 0u; (i < 9u) && !line_high(SDA_PIN); i++)
    {
        line_set(SCL_PIN, false);
        wait_half_bit();
        line_set(SCL_PIN, true);
        wait_half_bit();
    }
    /* Start and stop: the chip waits for its address again. */
    line_set(SDA_PIN, false);
    wait_half_bit();
    line_set(SDA_PIN, true);
    wait_half_bit();
    const bool ok = line_high(SDA_PIN) && line_high(SCL_PIN);
    take_pins(false);
    restart(hi2c);
    return ok;
}
