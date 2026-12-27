/* ecu_rtos_log.c - see ecu_rtos_log.h. Author: Mahad Faisal* (2026) */
#include "app/logging/ecu_rtos_log.h"

#include "app/logging/ecu_event_log.h"
#include "app/update/ecu_ams_link.h"
#include "drivers/can_rx_queue.h"
#include "shared/diag/interrupts_off.h"
#include "shared/diag/lock_wait.h"
#include "drivers/storage/sdcard_service.h"
#include "shared/diag/task_wait.h"
#include "shared/diag/timeline.h"
#include "main.h"

#define PERIOD_MS 1000u

enum { ADC3_LOCK, SD_CARD_LOCK, LOCKS };
enum { TORQUE_COMMAND, RAW_CAN_LOG, EVENT_ROWS, AMS_TEXT, CAN_RECEIVE, QUEUES };
#define PAGES (ECU_LOG_TASKS + 1u + LOCKS + QUEUES + ECU_BENCH_INTERRUPTS_OFF)

void ecu_rtos_log_tasks(const app_data_t *app, TaskHandle_t out[ECU_LOG_TASKS])
{
    const TaskHandle_t handle[ECU_LOG_TASKS] = {
        app->apps_task, app->bse_task, app->bppc_task, app->rtd_task, app->canbus_task, app->error_task,
        app->cool_task, app->acc_task, app->dashboard_task, app->logger_task, app->cli_task,
        xTaskGetIdleTaskHandle(), app->can_rx_task };
    for(uint32_t i = 0u; i < ECU_LOG_TASKS; i++) out[i] = handle[i];
}

static uint32_t in_10us(uint32_t cycles) { return cycles / (SystemCoreClock / 100000u); }

static uint32_t number_of(const TaskHandle_t task[ECU_LOG_TASKS], TaskHandle_t wanted)
{
    for(uint32_t i = 0u; (wanted != NULL) && (i < ECU_LOG_TASKS); i++)
    {
        if(task[i] == wanted) return i;
    }
    return RTOS_NOBODY;
}

static void lock_page(const TaskHandle_t task[ECU_LOG_TASKS], uint8_t which, lock_wait_t w, uint8_t payload[8])
{
    rtos_page_encode(RTOS_LOCK, which, in_10us(w.longest),
                     rtos_pair(number_of(task, w.waited), number_of(task, w.held)),
                     rtos_pair(w.waits, w.timeouts), payload);
}

static void interrupts_page(uint32_t now, uint8_t payload[8])
{
    static timeline_irq_t last;
    static uint32_t last_ms;
    const timeline_irq_t irq = timeline_irq_time();
    const uint32_t ms = (now != last_ms) ? (now - last_ms) : 1u;
    rtos_page_encode(RTOS_INTERRUPTS, 0u,
                     (uint32_t)(((uint64_t)(uint32_t)(irq.cycles - last.cycles) * 1000u) /
                                ((uint64_t)ms * (SystemCoreClock / 1000u))),
                     in_10us(irq.longest), ((irq.count - last.count) * 1000u) / ms, payload);
    last = irq;
    last_ms = now;
}

bool ecu_rtos_log_next(const app_data_t *app, const rtos_queue_t *raw_log, uint32_t now, uint8_t payload[8])
{
    static uint32_t start_ms;
    static uint8_t page;
    if((page == 0u) && ((uint32_t)(now - start_ms) < PERIOD_MS)) return false;
    if(page == 0u) start_ms = now;
    TaskHandle_t task[ECU_LOG_TASKS];
    ecu_rtos_log_tasks(app, task);

    for(; page < PAGES; page++)
    {
        uint8_t at = page;
        if(at < ECU_LOG_TASKS)
        {
            task_wait_t w;
            if(!task_wait_get(task[at], &w)) continue;      /* idle, or not in this build */
            rtos_page_encode(RTOS_TASK, at, w.late, w.skipped, in_10us(w.longest_job), payload);
            break;
        }
        at -= ECU_LOG_TASKS;
        if(at == 0u)
        {
            interrupts_page(now, payload);
            break;
        }
        at -= 1u;
        if(at < LOCKS)
        {
            lock_page(task, at, (at == (uint8_t)ADC3_LOCK) ? lock_wait_read(&app->adc3_wait) :
                                                             sdcard_service_lock_wait(), payload);
            break;
        }
        at -= LOCKS;
        if(at < QUEUES)
        {
            const canbus_t *const can = &app->board.canbus;
            const rtos_queue_t q =
                (at == (uint8_t)TORQUE_COMMAND) ? (rtos_queue_t){1u, 1u, can->tx_replaced_count + can->tx_dropped_count} :
                (at == (uint8_t)RAW_CAN_LOG)    ? *raw_log :
                (at == (uint8_t)EVENT_ROWS)     ? ecu_event_log_queue() :
                (at == (uint8_t)AMS_TEXT)       ? ecu_ams_link_queue() :
                    (rtos_queue_t){can_rx_queue_most(), CAN_RX_QUEUE_LENGTH, can_rx_queue_lost()};
            rtos_page_encode(RTOS_QUEUE, at, q.most, q.size, q.lost, payload);
            break;
        }
#if ECU_BENCH_INTERRUPTS_OFF
        {
            uint32_t where;
            const uint32_t longest = interrupts_off_longest(&where);
            rtos_page_encode(RTOS_INTERRUPTS_OFF, 0u, longest / (SystemCoreClock / 1000000u),
                             where >> 16u, where & 0xFFFFu, payload);
        }
#endif
        break;
    }
    const bool made = page < PAGES;
    page = (uint8_t)((page + 1u >= PAGES) ? 0u : (page + 1u));
    return made;
}
