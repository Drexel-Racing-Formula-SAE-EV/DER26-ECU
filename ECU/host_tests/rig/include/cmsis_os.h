/* cmsis_os.h. Author: Mahad Faisal* (2026) */
#ifndef RIG_CMSIS_H
#define RIG_CMSIS_H
#include <stdbool.h>
#include <stdint.h>
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
typedef void *osMutexId_t;
typedef enum { osOK = 0, osError = -1, osErrorTimeout = -2, osErrorResource = -3 } osStatus_t;
uint32_t osKernelGetTickCount(void);
osStatus_t osDelayUntil(uint32_t t);
osStatus_t osDelay(uint32_t ms);
osStatus_t osMutexAcquire(osMutexId_t m, uint32_t t);
osStatus_t osMutexRelease(osMutexId_t m);
TickType_t xTaskGetTickCount(void);
TickType_t xTaskPeriodicDelay(TickType_t *last, TickType_t period);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
void vTaskDelete(TaskHandle_t t);
BaseType_t xQueueReceive(QueueHandle_t q, void *item, uint32_t ticks);
#define pdMS_TO_TICKS(x) (x)
bool xPortIsInsideInterrupt(void);
#endif
