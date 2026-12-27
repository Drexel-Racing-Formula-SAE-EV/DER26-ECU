/*
 * can_rx_queue.h - received CAN messages on their way from the interrupt to the task that
 * reads them, app/tasks/can_rx_task.c. Author: Mahad Faisal* (2026)
 *
 * The CAN interrupts write, all at one priority, and that one task reads: no lock.
 */
#ifndef CAN_RX_QUEUE_H
#define CAN_RX_QUEUE_H
#include <stdbool.h>
#include <stdint.h>

#define CAN_RX_QUEUE_LENGTH 64u     /* power of two; at 1 Mbit/s the bus needs 7 ms to fill it */
/* Messages that only go into the log leave this much room for the ones the car needs. */
#define CAN_RX_QUEUE_RESERVED 16u

typedef struct
{
    uint32_t id;
    uint32_t tick;          /* HAL_GetTick() in the interrupt */
    uint8_t data[8];
    uint8_t length;
    bool is_standard;
    bool is_remote;
    bool needed;            /* FIFO0: AMS protected messages and the inverter */
} can_rx_frame_t;

/* Interrupt. False: no room, the message is lost. */
bool can_rx_put_isr(const can_rx_frame_t *frame);
/* Task. False: empty. */
bool can_rx_take(can_rx_frame_t *frame);
/* Messages written and taken so far, both wrap. */
uint32_t can_rx_written(void);
uint32_t can_rx_taken(void);
/* For the log. */
uint32_t can_rx_queue_most(void);
uint32_t can_rx_queue_lost(void);
#endif
