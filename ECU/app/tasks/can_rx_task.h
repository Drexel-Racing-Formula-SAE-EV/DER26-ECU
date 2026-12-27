/*
 * can_rx_task.h - reads the CAN messages that the interrupt stored.
 * Author: Mahad Faisal* (2026)
 */
#ifndef CAN_RX_TASK_H
#define CAN_RX_TASK_H
#include "app/app.h"

TaskHandle_t can_rx_task_start(app_data_t *data);
/* Reads all messages that wait. Only the task calls it, and the tests. */
void can_rx_drain(app_data_t *data);
#endif
