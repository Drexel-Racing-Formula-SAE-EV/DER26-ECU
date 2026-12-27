/* Rig overlay: the shared host stub plus what the ECU tasks need. Author: Mahad Faisal* (2026) */
#ifndef RIG_HAL_H
#define RIG_HAL_H
#include "../../include/stm32f7xx_hal.h"
#include <stdbool.h>
typedef struct { uint32_t n; } GPIO_TypeDef;
extern GPIO_TypeDef rig_port[8];
#define GPIOA (&rig_port[0])
#define GPIOB (&rig_port[1])
#define GPIOC (&rig_port[2])
#define GPIOD (&rig_port[3])
#define GPIOE (&rig_port[4])
#define GPIOF (&rig_port[5])
#define GPIOG (&rig_port[6])
#define GPIOH (&rig_port[7])
#define GPIO_PIN_0 0x0001u
#define GPIO_PIN_1 0x0002u
#define GPIO_PIN_2 0x0004u
#define GPIO_PIN_3 0x0008u
#define GPIO_PIN_4 0x0010u
#define GPIO_PIN_5 0x0020u
#define GPIO_PIN_6 0x0040u
#define GPIO_PIN_7 0x0080u
#define GPIO_PIN_8 0x0100u
#define GPIO_PIN_9 0x0200u
#define GPIO_PIN_10 0x0400u
#define GPIO_PIN_11 0x0800u
#define GPIO_PIN_12 0x1000u
#define GPIO_PIN_13 0x2000u
#define GPIO_PIN_14 0x4000u
#define GPIO_PIN_15 0x8000u
typedef enum { GPIO_PIN_RESET = 0, GPIO_PIN_SET } GPIO_PinState;
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin);
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState s);
typedef enum { HAL_CAN_STATE_LISTENING = 2 } HAL_CAN_StateTypeDef;
HAL_CAN_StateTypeDef HAL_CAN_GetState(CAN_HandleTypeDef *h);
HAL_StatusTypeDef HAL_CAN_ResetError(CAN_HandleTypeDef *h);
#endif
