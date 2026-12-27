/*
 * can_rx_task.c - reads the CAN messages that the interrupt stored: the AMS, the inverter
 * and the raw log. Author: Mahad Faisal* (2026)
 *
 * The highest task of all. So for the others a message still arrives in one piece, as when
 * the interrupt read it, and taskENTER_CRITICAL() still keeps it out. The ages of the
 * values count from the interrupt. If this task ever stopped, the AMS and the inverter
 * would go stale and the torque to zero.
 */
#include "app/tasks/can_rx_task.h"

#include "app/logging/ecu_data_logger.h"
#include "drivers/ams_link/ams.h"
#include "drivers/can_rx_queue.h"
#include "drivers/cm200.h"
#include "shared/diag/task_wait.h"

static StaticTask_t can_rx_task_tcb;
static StackType_t can_rx_task_stack[ECU_STACK_CAN_RX_WORDS];
static TaskHandle_t can_rx_task_handle = NULL;

static void count_accepted(app_data_t *app, const can_rx_frame_t *frame)
{
    canbus_t *const canbus = &app->board.canbus;
    canbus->rx_accepted_count++;
    if(!frame->needed)
    {
        return;
    }
    /* A message from before a receive fault does not show that receiving works again. */
    taskENTER_CRITICAL();
    canbus->rx0_accepted_count++;
    if(app->canbus_rx_fault && ((int32_t)(app->can_rx_fault_position - can_rx_taken()) >= 0))
    {
        app->can_rx_fault_accept_mark++;
    }
    taskEXIT_CRITICAL();
}

static void read_message(app_data_t *app, const can_rx_frame_t *frame)
{
    canbus_t *const canbus = &app->board.canbus;
    ams_t *const ams = &app->board.ams;
    cm200_t *const cm200 = &app->board.cm200;
    const bool known_ams = frame->is_standard && ams_is_known_can_id(frame->id);
    const bool known_cm200 = frame->is_standard && cm200_is_known_can_id(frame->id);
    bool parsed = false;

    if(frame->is_remote)
    {
        canbus->rx_remote_count++;
        if(known_ams)
        {
            ams->bad_rx_count++;
            ams_invalidate_can_frame(ams, frame->id);
        }
        if(known_cm200)
        {
            cm200->bad_rx_count++;
            cm200_invalidate_can_frame(cm200, frame->id);
        }
    }
    else if(known_ams)
    {
        parsed = ams_parse_can_frame(ams, frame->id, true, frame->length, frame->data, frame->tick);
    }
    else if(known_cm200)
    {
        parsed = cm200_parse_can_frame(cm200, frame->id, true, frame->length, frame->data, frame->tick);
    }

    ecu_data_logger_can_rx(frame->id, frame->is_standard, frame->is_remote, frame->length, frame->data,
                           known_ams, known_cm200, parsed, frame->tick);

    if(parsed)
    {
        count_accepted(app, frame);
    }
    else if(known_ams || known_cm200)
    {
        canbus->rx_malformed_count++;
    }
    else
    {
        canbus->rx_ignored_count++;
    }
}

void can_rx_drain(app_data_t *data)
{
    can_rx_frame_t frame;
    while(can_rx_take(&frame))
    {
        read_message(data, &frame);
    }
}

static void can_rx_task_fn(void *arg)
{
    app_data_t *const data = (app_data_t *)arg;
    for(;;)
    {
        can_rx_drain(data);
        (void)task_wait_wake(portMAX_DELAY);
    }
}

TaskHandle_t can_rx_task_start(app_data_t *data)
{
    if(data == NULL)
    {
        return NULL;
    }
    if(can_rx_task_handle == NULL)
    {
        can_rx_task_handle = xTaskCreateStatic(can_rx_task_fn,
            "CAN receive", ECU_STACK_CAN_RX_WORDS, (void *)data, CAN_RX_PRIO | portPRIVILEGE_BIT,
            can_rx_task_stack, &can_rx_task_tcb);
    }
    return can_rx_task_handle;
}
