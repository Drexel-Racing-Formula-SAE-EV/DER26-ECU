/* The chip header of the board, with a cycle counter that the emulator has. */
#ifndef KERNEL_TEST_MAIN_H
#define KERNEL_TEST_MAIN_H
#include "stm32f7xx.h"
#undef DWT
#define DWT (kernel_test_clock())
typedef struct { uint32_t CYCCNT, LAR, CTRL; } kernel_test_clock_t;
kernel_test_clock_t *kernel_test_clock(void);
uint32_t HAL_GetTick(void);
#endif
