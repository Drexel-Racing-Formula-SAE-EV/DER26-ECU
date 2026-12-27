/* Included before every file of the CAN fuzz test: the real chip headers, with
 * the instructions that a PC does not have taken out. Author: Mahad Faisal* (2026) */
#include "main.h"
#define __DSB() ((void)0)
#define __ISB() ((void)0)
#define __DMB() ((void)0)
#undef NVIC_DisableIRQ
#define NVIC_DisableIRQ(number) ((void)0)
#define SCB_InvalidateDCache_by_Addr(address, size) ((void)0)
#define SCB_CleanDCache_by_Addr(address, size) ((void)0)
