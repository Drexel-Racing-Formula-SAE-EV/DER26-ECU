/* ecu_pin_log.c - see ecu_pin_log.h. Author: Mahad Faisal* (2026) */
#include "app/logging/ecu_pin_log.h"

#include <string.h>

#include "app/app.h"
#include "app/logging/ecu_event_log.h"
#include "shared/diag/timeline.h"
#include "logic/faults/ecu_safety.h"
#include "main.h"

typedef struct
{
    ecu_pin_burst_t burst;
    uint32_t fault_ms;
    uint16_t fault_us;
    uint8_t in_cycle;
    bool in_fault;
} pin_state_t;

static pin_state_t state[ECU_PIN_COUNT];

bool ecu_pin_log_edge(ecu_pin_t pin, bool fault, uint32_t ms, uint16_t us)
{
    pin_state_t *const p = &state[pin];
    ecu_pin_burst_t *const b = &p->burst;
    if(b->edges == 0u)
    {
        b->first_ms = ms;
        b->first_us = us;
        b->shortest_us = UINT32_MAX;
    }
    if(fault && !p->in_fault)
    {
        p->fault_ms = ms;
        p->fault_us = us;
    }
    else if(!fault && p->in_fault)
    {
        const uint32_t width = ((ms - p->fault_ms) * 1000u) + us - p->fault_us;
        if(width < b->shortest_us) b->shortest_us = width;
    }
    p->in_fault = fault;
    b->last_ms = ms;
    b->edges++;
    p->in_cycle++;
    if(p->in_cycle < ECU_PIN_EDGES_PER_CYCLE) return false;
    b->capped = true;
    return true;
}

bool ecu_pin_log_take(ecu_pin_t pin, uint32_t now, ecu_pin_burst_t *out)
{
    pin_state_t *const p = &state[pin];
    p->in_cycle = 0u;
    if((p->burst.edges == 0u) ||
       (((uint32_t)(now - p->burst.last_ms) < ECU_PIN_QUIET_MS) &&
        ((uint32_t)(now - p->burst.first_ms) < ECU_PIN_BURST_MS)))
    {
        return false;
    }
    *out = p->burst;
    memset(&p->burst, 0, sizeof(p->burst));
    return true;
}

#if !ECU_HOST_TEST
#include "FreeRTOS.h"
#include "task.h"

/* Pins of different ports, but each with its own EXTI line. */
static const struct { GPIO_TypeDef *port; uint16_t mask; uint8_t number, port_code; } pins[ECU_PIN_COUNT] = {
    [ECU_PIN_INVERTER] = {MTR_Fault_GPIO_Port, MTR_Fault_Pin, 2u, 1u},   /* PB2 */
    [ECU_PIN_IMD] = {IMD_Fail_GPIO_Port, IMD_Fail_Pin, 14u, 5u},         /* PF14 */
    [ECU_PIN_BMS] = {BMS_Fail_GPIO_Port, BMS_Fail_Pin, 15u, 5u},         /* PF15 */
    [ECU_PIN_BSPD] = {BSPD_OK_GPIO_Port, BSPD_OK_Pin, 13u, 4u},          /* PE13 */
};
#define ALL_LINES ((1u << 2u) | (1u << 13u) | (1u << 14u) | (1u << 15u))

static bool is_fault(ecu_pin_t pin)
{
    const bool high = (pins[pin].port->IDR & pins[pin].mask) != 0u;
    switch(pin)
    {
    case ECU_PIN_INVERTER: return ECU_MTR_FAULT_ACTIVE_HIGH ? high : !high;
    case ECU_PIN_IMD:      return ECU_IMD_FAIL_ACTIVE_HIGH ? high : !high;
    case ECU_PIN_BMS:      return ECU_BMS_FAIL_ACTIVE_HIGH ? high : !high;
    default:               return ecu_bspd_raw_is_fault(high);
    }
}

void ecu_pin_log_start(void)
{
    _Static_assert((MTR_Fault_Pin == (1u << 2u)) && (IMD_Fail_Pin == (1u << 14u)) &&
                   (BMS_Fail_Pin == (1u << 15u)) && (BSPD_OK_Pin == (1u << 13u)), "EXTI lines");
    __HAL_RCC_SYSCFG_CLK_ENABLE();
    for(uint32_t i = 0u; i < (uint32_t)ECU_PIN_COUNT; i++)
    {
        const uint32_t shift = (pins[i].number % 4u) * 4u;
        volatile uint32_t *const select = &SYSCFG->EXTICR[pins[i].number / 4u];
        *select = (*select & ~(0xFu << shift)) | ((uint32_t)pins[i].port_code << shift);
        state[i].in_fault = is_fault((ecu_pin_t)i);
    }
    EXTI->RTSR |= ALL_LINES;
    EXTI->FTSR |= ALL_LINES;
    EXTI->PR = ALL_LINES;
    EXTI->IMR |= ALL_LINES;
    /* Below the critical sections of FreeRTOS: a pulse during one is seen late. */
    HAL_NVIC_SetPriority(EXTI2_IRQn, 6u, 0u);
    HAL_NVIC_SetPriority(EXTI15_10_IRQn, 6u, 0u);
    HAL_NVIC_EnableIRQ(EXTI2_IRQn);
    HAL_NVIC_EnableIRQ(EXTI15_10_IRQn);
}

static void edges(void)
{
    const uint32_t pending = EXTI->PR & EXTI->IMR & ALL_LINES;
    EXTI->PR = pending;
    /* TIM7 counts the microseconds of the HAL tick, which may be due. */
    uint32_t ms = HAL_GetTick();
    uint32_t us = TIM7->CNT;
    if(((TIM7->SR & TIM_SR_UIF) != 0u) && (us < 500u)) ms++;
    if(us > 999u) us = 999u;
    for(uint32_t i = 0u; i < (uint32_t)ECU_PIN_COUNT; i++)
    {
        const uint32_t line = 1u << pins[i].number;
        if(((pending & line) != 0u) &&
           ecu_pin_log_edge((ecu_pin_t)i, is_fault((ecu_pin_t)i), ms, (uint16_t)us))
        {
            EXTI->IMR &= ~line;
        }
    }
}

void EXTI2_IRQHandler(void) { timeline_irq_enter(); edges(); timeline_irq_exit(); }
void EXTI15_10_IRQHandler(void) { timeline_irq_enter(); edges(); timeline_irq_exit(); }

void ecu_pin_log_poll(uint32_t now)
{
    ecu_pin_burst_t burst;
    for(uint32_t i = 0u; i < (uint32_t)ECU_PIN_COUNT; i++)
    {
        taskENTER_CRITICAL();
        const bool done = ecu_pin_log_take((ecu_pin_t)i, now, &burst);
        const uint32_t line = 1u << pins[i].number;
        if((EXTI->IMR & line) == 0u)
        {
            EXTI->PR = line;
            EXTI->IMR |= line;
        }
        taskEXIT_CRITICAL();
        if(done) ecu_event_log_pin((ecu_pin_t)i, &burst);
    }
}
#endif
