/* logger_board.h - see logger_board.c. Author: Mahad Faisal* (2026) */
#ifndef LOGGER_BOARD_H
#define LOGGER_BOARD_H
#include <stdint.h>

extern volatile uint32_t tick_cycles;   /* DWT->CYCCNT at the last tick */
void logger_board_new_card(void);       /* formatted, before the scheduler */
void logger_board_start(void);          /* last thing before the scheduler */
void test_every_ms(void);               /* of the test, in the tick interrupt */
#endif
