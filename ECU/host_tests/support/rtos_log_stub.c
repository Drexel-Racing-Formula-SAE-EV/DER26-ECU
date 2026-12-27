/* Host tests: no timeline, a mutex is always free, and no processor time is measured.
 * Author: Mahad Faisal* (2026) */
#include "shared/diag/lock_wait.h"
#include "drivers/task_time.h"
#include "shared/diag/task_wait.h"
#include "shared/diag/timeline.h"

void timeline_add(uint32_t what, uint32_t who, uint32_t more) { (void)what; (void)who; (void)more; }
void timeline_irq_enter(void) {}
void timeline_irq_exit(void) {}
bool timeline_freeze(timeline_reason_t reason, uint8_t who) { (void)reason; (void)who; return false; }
osStatus_t lock_wait_acquire(lock_wait_t *lock, osMutexId_t mutex, uint32_t timeout)
{
    (void)lock; (void)mutex; (void)timeout;
    return osOK;
}
__attribute__((weak)) uint32_t SystemCoreClock = 216000000u;
bool task_time_get(const void *task, task_time_t *out) { (void)task; (void)out; return false; }
void vTaskSuspend(TaskHandle_t task) { (void)task; }
__attribute__((weak)) void task_wake_isr(TaskHandle_t task) { (void)task; }
