/* task.h. Author: Mahad Faisal* (2026) */
#ifndef HOST_TASK_H
#define HOST_TASK_H
#include <stdint.h>
#include "FreeRTOS.h"
typedef void *TaskHandle_t;
void taskYIELD(void);
TaskHandle_t xTaskCreateStatic(void (*task_fn)(void *), const char *name,
                              uint32_t stack_depth, void *arg,
                              UBaseType_t priority, StackType_t *stack,
                              StaticTask_t *tcb);
UBaseType_t uxTaskGetStackHighWaterMark(TaskHandle_t task);
TaskHandle_t xTaskGetIdleTaskHandle(void);
TickType_t xTaskGetTickCount(void);
TaskHandle_t xTaskGetCurrentTaskHandle(void);
TickType_t xTaskPeriodicDelay(TickType_t *last, TickType_t period);
void vTaskSuspend(TaskHandle_t task);
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t longest);
void vTaskNotifyGiveFromISR(TaskHandle_t task, BaseType_t *woken);
#define taskSCHEDULER_SUSPENDED 0
#define taskSCHEDULER_NOT_STARTED 1
#define taskSCHEDULER_RUNNING 2
BaseType_t xTaskGetSchedulerState(void);
#ifndef pdMS_TO_TICKS
#define pdMS_TO_TICKS(ms) (ms)
#endif
#define taskENTER_CRITICAL() do { } while(0)
#define taskEXIT_CRITICAL() do { } while(0)
#endif
