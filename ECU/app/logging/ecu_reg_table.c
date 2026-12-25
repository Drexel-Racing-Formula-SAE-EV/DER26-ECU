/* ecu_reg_table.c - see ecu_reg_table.h. Author: Mahad Faisal* (2026) */
#include "app/logging/ecu_reg_table.h"

#include "main.h"

#define REG_START_MS 5000u      /* every task has set up its hardware by then */
#define REG_PERIOD_MS 1000u

#define ADC_SETUP (ADC_CR1_RES | ADC_CR1_SCAN | ADC_CR1_DISCEN)
#define CAN_SETUP (CAN_MCR_TTCM | CAN_MCR_ABOM | CAN_MCR_AWUM | CAN_MCR_NART | \
                   CAN_MCR_RFLM | CAN_MCR_TXFP)
/* The SD card driver changes the speed, the HAL the receive threshold. */
#define SPI_SETUP1 (~(uint32_t)(SPI_CR1_SPE | SPI_CR1_BR))
#define SPI_SETUP2 (~(uint32_t)SPI_CR2_FRXTH)
#define I2C_SETUP (I2C_CR1_ANFOFF | I2C_CR1_DNF)
#define ALL UINT32_MAX
/* CCMR1, CCMR2, CCER and PSC, ARR. The duty cycles change all the time. */
#define TIMER(n) { "TIM" #n "_MODE", &TIM##n->CCMR1, 3u, ALL }, \
                 { "TIM" #n "_PERIOD", &TIM##n->PSC, 2u, ALL }

static const reg_entry_t table[] = {
    { "CAN_BTR", &CAN1->BTR, 1u, ALL },
    { "CAN_MCR", &CAN1->MCR, 1u, CAN_SETUP },
    { "CAN_FILTER_MODE", &CAN1->FM1R, 1u, ALL },
    { "CAN_FILTER_SCALE", &CAN1->FS1R, 1u, ALL },
    { "CAN_FILTER_FIFO", &CAN1->FFA1R, 1u, ALL },
    { "CAN_FILTER_ON", &CAN1->FA1R, 1u, ALL },
    { "CAN_FILTERS", &CAN1->sFilterRegister[0].FR1, 28u, ALL },
    { "ADC1_CR1", &ADC1->CR1, 1u, ADC_SETUP },
    { "ADC1_SAMPLE_TIME", &ADC1->SMPR1, 2u, ALL },
    { "ADC2_CR1", &ADC2->CR1, 1u, ADC_SETUP },
    { "ADC2_SAMPLE_TIME", &ADC2->SMPR1, 2u, ALL },
    { "ADC3_CR1", &ADC3->CR1, 1u, ADC_SETUP },
    { "ADC3_SAMPLE_TIME", &ADC3->SMPR1, 2u, ALL },
    { "ADC_CLOCK", &ADC123_COMMON->CCR, 1u, ADC_CCR_ADCPRE },
    { "SPI6_CR1", &SPI6->CR1, 1u, SPI_SETUP1 },
    { "SPI6_CR2", &SPI6->CR2, 1u, SPI_SETUP2 },
    { "I2C2_FILTER", &I2C2->CR1, 1u, I2C_SETUP },
    { "I2C2_TIMING", &I2C2->TIMINGR, 1u, ALL },
    TIMER(3), TIMER(4), TIMER(5),
    { "GPIOA_MODE", &GPIOA->MODER, 1u, ALL },
    { "GPIOB_MODE", &GPIOB->MODER, 1u, ALL },
    { "GPIOC_MODE", &GPIOC->MODER, 1u, ALL },
    { "GPIOD_MODE", &GPIOD->MODER, 1u, ALL },
    { "GPIOE_MODE", &GPIOE->MODER, 1u, ALL },
    { "GPIOF_MODE", &GPIOF->MODER, 1u, ALL },
    { "GPIOG_MODE", &GPIOG->MODER, 1u, ALL },
};
_Static_assert((sizeof(table) / sizeof(table[0])) <= REG_CHECK_MAX, "register table too long");

void ecu_reg_check_poll(uint32_t now_ms, reg_report_t report)
{
    static reg_check_t check;
    static uint32_t last_ms;
    if((now_ms < REG_START_MS) || ((uint32_t)(now_ms - last_ms) < REG_PERIOD_MS))
    {
        return;
    }
    last_ms = now_ms;
    reg_check_run(&check, table, (uint8_t)(sizeof(table) / sizeof(table[0])), report, NULL);
}

uint8_t ecu_brownout_code(void) { return reg_brownout_code(FLASH->OPTCR); }
