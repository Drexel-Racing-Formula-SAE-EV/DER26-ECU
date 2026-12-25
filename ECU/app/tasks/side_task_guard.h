/*
 * side_task_guard.h - stop a side task that hangs.
 * Author: Mahad Faisal* (2026)
 *
 * The command line, accelerometer, dashboard and logger tasks do nothing the car needs.
 * One that hangs would take all the time of those below it. Every 100 ms the error task adds up the
 * processor time each of them had in the last second. Over 800 ms it is suspended until the
 * next start of the ECU, with an event in the log and a bit in 0x6F0. No other task is ever
 * touched, and nothing of the car changes.
 */
#ifndef SIDE_TASK_GUARD_H
#define SIDE_TASK_GUARD_H
#include <stdint.h>

#include "app/app.h"

#define SIDE_TASK_LIMIT_MS 800u     /* in the last second */

/* Error task, every cycle. Sets data->side_tasks_stopped. */
void side_task_guard_poll(app_data_t *data, uint32_t now_ms);
#endif
