/* The parts of the board header that the real SD driver uses. */
#ifndef ECU_HOST_SDSIM_MAIN_H
#define ECU_HOST_SDSIM_MAIN_H
#include "../../include/main.h"

typedef struct { uintptr_t tag; } GPIO_TypeDef;
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
extern SPI_HandleTypeDef hspi6;
#define SD_SPI_HANDLE hspi6
#define SPI6_NSS_GPIO_Port ((GPIO_TypeDef *)0)
#define SPI6_NSS_Pin 0u
#define SPI_CR1_BR 0u
#define SPI_BAUDRATEPRESCALER_256 0u
#define SPI_BAUDRATEPRESCALER_8 0u
#define __HAL_SPI_ENABLE(h) ((void)(h))
#define __HAL_SPI_DISABLE(h) ((void)(h))
#define MODIFY_REG(reg, clear, set) ((void)0)
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState on);
void HAL_Delay(uint32_t ms);
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *hspi, const uint8_t *tx,
                                          uint8_t *rx, uint16_t size, uint32_t timeout);
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *hspi, const uint8_t *tx,
                                   uint16_t size, uint32_t timeout);
/* For the CAN error counters and the processor time in the log. */
typedef struct { uint32_t ESR; } host_can_t;
extern host_can_t host_can1;
#undef CAN1
#define CAN1 (&host_can1)
#define CAN_ESR_TEC_Pos 16u
#define CAN_ESR_TEC 0x00FF0000u
#define CAN_ESR_REC_Pos 24u
#define CAN_ESR_REC 0xFF000000u
extern uint32_t SystemCoreClock;
#endif
