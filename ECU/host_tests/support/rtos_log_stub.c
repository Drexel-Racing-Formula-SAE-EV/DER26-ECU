/* Host tests: no timeline, and a mutex is always free. */
#include "drivers/lock_wait.h"
#include "drivers/timeline.h"

void timeline_add(uint32_t what, uint32_t who, uint32_t more) { (void)what; (void)who; (void)more; }
void timeline_irq_enter(void) {}
void timeline_irq_exit(void) {}
bool timeline_freeze(timeline_reason_t reason, uint8_t who) { (void)reason; (void)who; return false; }
osStatus_t lock_wait_acquire(lock_wait_t *lock, osMutexId_t mutex, uint32_t timeout)
{
    (void)lock; (void)mutex; (void)timeout;
    return osOK;
}
