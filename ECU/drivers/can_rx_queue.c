/* can_rx_queue.c - see can_rx_queue.h. Author: Mahad Faisal* (2026) */
#include "drivers/can_rx_queue.h"

static can_rx_frame_t queue[CAN_RX_QUEUE_LENGTH];
static volatile uint32_t written, taken, most, lost;

bool can_rx_put_isr(const can_rx_frame_t *frame)
{
    const uint32_t at = written, used = at - taken;
    if(used >= (frame->needed ? CAN_RX_QUEUE_LENGTH : (CAN_RX_QUEUE_LENGTH - CAN_RX_QUEUE_RESERVED)))
    {
        lost++;
        return false;
    }
    queue[at % CAN_RX_QUEUE_LENGTH] = *frame;
    __atomic_signal_fence(__ATOMIC_SEQ_CST);    /* the message before its number */
    written = at + 1u;
    if((used + 1u) > most) most = used + 1u;
    return true;
}

bool can_rx_take(can_rx_frame_t *frame)
{
    const uint32_t at = taken;
    if(at == written) return false;
    __atomic_signal_fence(__ATOMIC_SEQ_CST);
    *frame = queue[at % CAN_RX_QUEUE_LENGTH];
    __atomic_signal_fence(__ATOMIC_SEQ_CST);    /* the copy before the place is free */
    taken = at + 1u;
    return true;
}

uint32_t can_rx_written(void) { return written; }
uint32_t can_rx_taken(void) { return taken; }
uint32_t can_rx_queue_most(void) { return most; }
uint32_t can_rx_queue_lost(void) { return lost; }
